#include <stdbool.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_console.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "espnow_protocol.h"
#include "espnow_slave.h"
#include "external_comms.h"
#include "oled_display.h"
#include "servo.h"
#include "ultrasonic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

/* ULN2003 -> 28BYJ-48 */
#define ULN_IN1_GPIO GPIO_NUM_3
#define ULN_IN2_GPIO GPIO_NUM_4
#define ULN_IN3_GPIO GPIO_NUM_5
#define ULN_IN4_GPIO GPIO_NUM_6

/* Conveyor relay: HIGH = run, LOW = stop (3.3 V ESP32-S3 logic). */
#define CONVEYOR_RELAY_GPIO GPIO_NUM_8

#define PROMPT_STR "claw> "

/* Adjust these two values if your claw opens/closes in the opposite direction or too far. */
#define OPEN_DIRECTION 1
#define CLOSE_DIRECTION -1
#define DEFAULT_OPEN_STEPS 1024U
#define DEFAULT_STEP_DELAY_US 1200U
#define MIN_STEP_DELAY_US 500U
#define MAX_STEP_DELAY_US 50000U
#define MAX_OPEN_STEPS 20000U
#define OBJECT_DETECT_DISTANCE_CM 10U
#define OBJECT_DETECT_SAMPLES 3U
#define ULTRASONIC_POLL_MS 60U
#define CONVEYOR_SETTLE_MS 1500U
#define MG90D_TEST_SETTLE_MS 1500U
#define MG90D_TEST_MAX_CYCLES 3U

/* Feeder-arm MG90D gripper angles on SERVO_GPIO (GPIO7).
 * Pulse range: 500-2500 us, centre=1500 us at 90 degrees.
 * Safe operating window for MG90D digital servos is ~1000-2000 us;
 * stay within 45-135 degrees to avoid marginal pulse widths. */
#define FEEDER_GRIPPER_GRAB_ANGLE  45U
#define FEEDER_GRIPPER_RELEASE_ANGLE 135U

static const char *TAG = "CLAW";

typedef enum {
    CLAW_IDLE = 0,
    CLAW_OPENING,
    CLAW_CLOSING,
} claw_state_t;

static volatile claw_state_t s_claw_state = CLAW_IDLE;
static volatile uint32_t s_open_steps_remaining = 0;
static uint32_t s_open_steps = DEFAULT_OPEN_STEPS;
static uint32_t s_step_delay_us = DEFAULT_STEP_DELAY_US;
static uint8_t s_uln_phase = 0;
static bool s_conveyor_running = false;
static bool s_servo_ready = false;

typedef struct {
    uint32_t red;
    uint32_t blue;
    uint32_t green;
    uint32_t gray;
} color_counts_t;

typedef struct {
    uint32_t red;
    uint32_t blue;
    uint32_t green;
    uint32_t gray;
    uint32_t unknown;
} openmv_test_counts_t;

static color_counts_t s_color_counts[4];
/* OpenMV communication test counters: zeroed automatically at power-on. */
static openmv_test_counts_t s_openmv_test_counts;
static display_task_t s_task;
static bool s_position_complete[4];
static uint8_t s_pending_position;
static openmv_color_t s_pending_color;
static uint8_t s_task_item_count;
static bool s_picker_cal_done;
static bool s_feeder_cal_done;

typedef enum {
    WORKFLOW_IDLE,
    WORKFLOW_WAIT_ARMS_CAL,
    WORKFLOW_WAIT_FEEDER,
    WORKFLOW_WAIT_OPENMV_COLOR,
    WORKFLOW_WAIT_OBJECT,
    WORKFLOW_WAIT_PICKER,
    WORKFLOW_POSITION_TEST,
} workflow_state_t;
static volatile workflow_state_t s_workflow_state = WORKFLOW_IDLE;

typedef struct {
    char step[17];
    char detail[17];
    char target[17];
    char io[17];
} oled_status_t;

static QueueHandle_t s_oled_status_queue;
static esp_err_t s_oled_init_err = ESP_FAIL;

static const char *oled_color_name(openmv_color_t color)
{
    static const char *const names[] = {"RED", "GREEN", "BLUE", "GRAY"};
    return color <= OPENMV_COLOR_GRAY ? names[color] : "-";
}

static const char *oled_claw_name(void)
{
    if (s_claw_state == CLAW_OPENING) {
        return "OPEN";
    }
    if (s_claw_state == CLAW_CLOSING) {
        return "CLOSE";
    }
    return "IDLE";
}

static uint8_t completed_item_count(void)
{
    uint8_t completed = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        if (s_position_complete[i]) {
            ++completed;
        }
    }
    return completed;
}

static void oled_status_post(const char *step, const char *fmt, ...)
{
    if (s_oled_status_queue == NULL) {
        return;
    }

    oled_status_t status = {0};
    snprintf(status.step, sizeof(status.step), "STEP:%-11.11s", step);

    va_list args;
    va_start(args, fmt);
    (void)vsnprintf(status.detail, sizeof(status.detail), fmt, args);
    va_end(args);

    if (s_pending_position >= 1 && s_pending_position <= 4 &&
        s_pending_color <= OPENMV_COLOR_GRAY) {
        snprintf(status.target, sizeof(status.target), "P:%u C:%s %u/%u",
                 s_pending_position, oled_color_name(s_pending_color),
                 completed_item_count(), s_task_item_count);
    } else {
        snprintf(status.target, sizeof(status.target), "P:- C:- %u/%u",
                 completed_item_count(), s_task_item_count);
    }
    snprintf(status.io, sizeof(status.io), "B:%s C:%s",
             s_conveyor_running ? "ON" : "OFF", oled_claw_name());

    /* Queue length is one: always retain the newest diagnostic snapshot. */
    (void)xQueueOverwrite(s_oled_status_queue, &status);
}

static void oled_status_task(void *arg)
{
    (void)arg;
    oled_status_t status;
    while (true) {
        if (xQueueReceive(s_oled_status_queue, &status, portMAX_DELAY) == pdTRUE) {
            oled_show_status(status.step, status.detail, status.target, status.io);
        }
    }
}

static esp_err_t oled_status_start(void)
{
    s_oled_status_queue = xQueueCreate(1, sizeof(oled_status_t));
    if (s_oled_status_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(oled_status_task, "oled_status", 3072, NULL, 2, NULL) != pdPASS) {
        vQueueDelete(s_oled_status_queue);
        s_oled_status_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* 28BYJ-48 eight-phase half-step sequence: IN1, IN2, IN3, IN4. */
static const uint8_t ULN_HALF_STEP_SEQUENCE[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1},
};

static void uln2003_release(void)
{
    gpio_set_level(ULN_IN1_GPIO, 0);
    gpio_set_level(ULN_IN2_GPIO, 0);
    gpio_set_level(ULN_IN3_GPIO, 0);
    gpio_set_level(ULN_IN4_GPIO, 0);
}

static void uln2003_apply_phase(uint8_t phase)
{
    const uint8_t *levels = ULN_HALF_STEP_SEQUENCE[phase & 0x07U];
    gpio_set_level(ULN_IN1_GPIO, levels[0]);
    gpio_set_level(ULN_IN2_GPIO, levels[1]);
    gpio_set_level(ULN_IN3_GPIO, levels[2]);
    gpio_set_level(ULN_IN4_GPIO, levels[3]);
}

static void uln2003_step(int direction)
{
    if (direction >= 0) {
        s_uln_phase = (uint8_t)((s_uln_phase + 1U) & 0x07U);
    } else {
        s_uln_phase = (uint8_t)((s_uln_phase + 7U) & 0x07U);
    }

    uln2003_apply_phase(s_uln_phase);
    esp_rom_delay_us(s_step_delay_us);
    taskYIELD();
}

static esp_err_t configure_output_pins(void)
{
    const uint64_t output_pin_mask =
        (1ULL << ULN_IN1_GPIO) |
        (1ULL << ULN_IN2_GPIO) |
        (1ULL << ULN_IN3_GPIO) |
        (1ULL << ULN_IN4_GPIO) |
        (1ULL << CONVEYOR_RELAY_GPIO);

    const gpio_config_t config = {
        .pin_bit_mask = output_pin_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        return err;
    }

    uln2003_release();
    gpio_set_level(CONVEYOR_RELAY_GPIO, 0);
    return ESP_OK;
}

static void conveyor_set_running(bool running)
{
    gpio_set_level(CONVEYOR_RELAY_GPIO, running ? 1 : 0);
    s_conveyor_running = running;
    ESP_LOGI(TAG, "Conveyor %s", running ? "running" : "stopped");
    oled_status_post(running ? "BELT ON" : "BELT OFF", "Relay GPIO8 %s",
                     running ? "HIGH" : "LOW");
}

static uint32_t *color_count_member(color_counts_t *counts, openmv_color_t color)
{
    if (color == OPENMV_COLOR_RED) {
        return &counts->red;
    } else if (color == OPENMV_COLOR_BLUE) {
        return &counts->blue;
    } else if (color == OPENMV_COLOR_GREEN) {
        return &counts->green;
    } else if (color == OPENMV_COLOR_GRAY) {
        return &counts->gray;
    }
    return NULL;
}

static bool workflow_finished(void)
{
    for (uint8_t i = 0; i < 4; ++i) {
        if (s_task.position_color[i] != OPENMV_COLOR_UNKNOWN && !s_position_complete[i]) {
            return false;
        }
    }
    return true;
}

static bool find_next_target(uint8_t *position, openmv_color_t *color)
{
    for (uint8_t i = 0; i < 4; ++i) {
        if (s_task.position_color[i] != OPENMV_COLOR_UNKNOWN && !s_position_complete[i]) {
            *position = i + 1;
            *color = s_task.position_color[i];
            return true;
        }
    }
    return false;
}

static void send_workflow(uint8_t type, uint8_t position, uint8_t color)
{
    const esp_err_t err = espnow_slave_send_workflow(type, position, color);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW type=0x%02X send failed: %s", type,
                 esp_err_to_name(err));
        oled_status_post("ERROR", "ESPNOW TX %02X", type);
    }
}

static void request_next_feeder_block(void)
{
    uint8_t position = 0;
    openmv_color_t color = OPENMV_COLOR_UNKNOWN;
    if (!find_next_target(&position, &color)) {
        return;
    }
    s_pending_position = position;
    s_pending_color = color;
    s_workflow_state = WORKFLOW_WAIT_FEEDER;
    oled_status_post("WAIT FEEDER", "Place P%u %s", position,
                     oled_color_name(color));
    send_workflow(FEEDER_CMD_PLACE, position, color);
    ESP_LOGI(TAG, "Waiting for feeder arm: position=%u color=%u", position, color);
}

static void start_feeder_task(void)
{
    oled_status_post("TASK SEND", "%u blocks", s_task_item_count);
    send_workflow(FEEDER_CMD_TASK_RESET, 0, 0);
    for (uint8_t i = 0; i < 4; ++i) {
        if (s_task.position_color[i] != OPENMV_COLOR_UNKNOWN) {
            send_workflow(FEEDER_CMD_TASK_ITEM, i + 1, s_task.position_color[i]);
        }
    }
    send_workflow(FEEDER_CMD_TASK_COMMIT, s_task_item_count, 0);
    ESP_LOGI(TAG, "Both arms initialized; task transferred to feeder (%u blocks)",
             s_task_item_count);
    request_next_feeder_block();
}

static bool validate_task_inventory(const display_task_t *task, uint8_t *item_count)
{
    uint8_t inventory_used[4] = {0};
    *item_count = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        const openmv_color_t color = task->position_color[i];
        if (color == OPENMV_COLOR_UNKNOWN) {
            continue;
        }
        if (color > OPENMV_COLOR_GRAY || ++inventory_used[color] > 3U) {
            return false;
        }
        ++(*item_count);
    }
    return *item_count > 0;
}

static void handle_openmv_color(openmv_color_t color)
{
    static const char *color_names[] = {"RED", "GREEN", "BLUE", "GRAY"};

    if (color == OPENMV_COMMAND_OK) {
        printf("Received OpenMV OK command\n");
        oled_status_post("OPENMV OK", "UART command OK");
        return;
    }
    if (color != OPENMV_COLOR_UNKNOWN) {
        printf("Received OpenMV color: %s\n", color_names[color]);
    }
    if (color == OPENMV_COLOR_RED) {
        ++s_openmv_test_counts.red;
    } else if (color == OPENMV_COLOR_GREEN) {
        ++s_openmv_test_counts.green;
    } else if (color == OPENMV_COLOR_BLUE) {
        ++s_openmv_test_counts.blue;
    } else if (color == OPENMV_COLOR_GRAY) {
        ++s_openmv_test_counts.gray;
    } else {
        ++s_openmv_test_counts.unknown;
    }
    printf("OpenMV counts: RED=%lu GREEN=%lu BLUE=%lu GRAY=%lu UNKNOW=%lu\n",
           (unsigned long)s_openmv_test_counts.red,
           (unsigned long)s_openmv_test_counts.green,
           (unsigned long)s_openmv_test_counts.blue,
           (unsigned long)s_openmv_test_counts.gray,
           (unsigned long)s_openmv_test_counts.unknown);

    if (color == OPENMV_COLOR_UNKNOWN) {
        oled_status_post("OPENMV BAD", "Unknown color");
        return;
    }
    if (s_workflow_state != WORKFLOW_WAIT_OPENMV_COLOR) {
        return;
    }
    if (color != s_pending_color) {
        ESP_LOGW(TAG, "OpenMV color mismatch: expected=%u received=%u",
                 s_pending_color, color);
        oled_status_post("COLOR ERROR", "Need:%s Got:%s",
                         oled_color_name(s_pending_color), oled_color_name(color));
        return;
    }
    s_workflow_state = WORKFLOW_WAIT_OBJECT;
    oled_status_post("WAIT OBJECT", "Color %s OK", oled_color_name(color));
    ESP_LOGI(TAG, "OpenMV confirmed target color; ultrasonic monitoring enabled");
}

static void handle_display_task(const display_task_t *task)
{
    static const char *color_names[] = {"RED", "GREEN", "BLUE", "GRAY", "UNKNOW"};
    printf("Serial display task OK\n");
    for (uint8_t position = 0; position < 4; ++position) {
        const openmv_color_t color = task->position_color[position];
        printf("  Position %u: %s\n", position + 1, color_names[color]);
    }
    if (s_workflow_state != WORKFLOW_IDLE) {
        ESP_LOGW(TAG, "A workflow is already running; display task ignored");
        oled_status_post("TASK IGNORED", "Workflow busy");
        return;
    }
    uint8_t item_count = 0;
    if (!validate_task_inventory(task, &item_count)) {
        ESP_LOGE(TAG, "Task rejected: select at least one position and no more than 3 of each color");
        oled_status_post("TASK ERROR", "Invalid inventory");
        return;
    }
    s_task = *task;
    s_task_item_count = item_count;
    memset(s_position_complete, 0, sizeof(s_position_complete));
    memset(s_color_counts, 0, sizeof(s_color_counts));
    conveyor_set_running(false);

    /* Both arm masters receive this broadcast and initialize concurrently. */
    s_picker_cal_done = false;
    s_feeder_cal_done = false;
    s_workflow_state = WORKFLOW_WAIT_ARMS_CAL;
    oled_status_post("CAL ARMS", "Picker:- Feed:-");
    send_workflow(WORKFLOW_CMD_CAL, 0, 0);
    ESP_ERROR_CHECK(display_send_text("page(classify);\r\n"));
    ESP_LOGI(TAG, "Task accepted; waiting for both arms to finish CAL");
}

static void ultrasonic_monitor_task(void *arg)
{
    (void)arg;
    uint8_t consecutive_hits = 0;
    while (true) {
        if (s_workflow_state != WORKFLOW_WAIT_OBJECT) {
            consecutive_hits = 0;
            vTaskDelay(pdMS_TO_TICKS(ULTRASONIC_POLL_MS));
            continue;
        }

        uint32_t distance_cm = UINT32_MAX;
        const esp_err_t distance_err = ultrasonic_get_distance(&distance_cm);
        if (distance_err == ESP_OK && distance_cm <= OBJECT_DETECT_DISTANCE_CM) {
            ++consecutive_hits;
        } else {
            consecutive_hits = 0;
        }
        if (distance_err == ESP_OK) {
            oled_status_post("WAIT OBJECT", "Dist:%lucm Hit:%u",
                             (unsigned long)distance_cm, consecutive_hits);
        } else {
            oled_status_post("WAIT OBJECT", "Dist:-- Hit:0");
        }
        if (consecutive_hits < OBJECT_DETECT_SAMPLES) {
            vTaskDelay(pdMS_TO_TICKS(ULTRASONIC_POLL_MS));
            continue;
        }

        ESP_LOGI(TAG, "Object arrived at %lu cm; conveyor settling for %u ms",
                 (unsigned long)distance_cm, CONVEYOR_SETTLE_MS);
        oled_status_post("OBJECT FOUND", "Dist:%lucm settle",
                         (unsigned long)distance_cm);
        vTaskDelay(pdMS_TO_TICKS(CONVEYOR_SETTLE_MS));
        if (s_workflow_state != WORKFLOW_WAIT_OBJECT) {
            consecutive_hits = 0;
            continue;
        }
        conveyor_set_running(false);
        s_workflow_state = WORKFLOW_WAIT_PICKER;
        oled_status_post("WAIT PICKER", "PICK sent P%u", s_pending_position);
        send_workflow(WORKFLOW_CMD_PICK, s_pending_position, s_pending_color);
        ESP_LOGI(TAG, "Waiting for original picker PICK_DONE, position=%u",
                 s_pending_position);
        consecutive_hits = 0;
    }
}

static void handle_master_workflow_event(uint8_t type, uint8_t position, uint8_t color)
{
    if (type == WORKFLOW_EVT_CAL_DONE) {
        if (s_workflow_state != WORKFLOW_WAIT_ARMS_CAL || color != 0U) {
            return;
        }
        if (position == WORKFLOW_ARM_PICKER) {
            s_picker_cal_done = true;
            ESP_LOGI(TAG, "Original picker arm CAL_DONE");
            oled_status_post("CAL PICK OK", "Picker:OK Feed:%s",
                             s_feeder_cal_done ? "OK" : "-");
        } else if (position == WORKFLOW_ARM_FEEDER) {
            s_feeder_cal_done = true;
            ESP_LOGI(TAG, "Feeder arm CAL_DONE");
            oled_status_post("CAL FEED OK", "Picker:%s Feed:OK",
                             s_picker_cal_done ? "OK" : "-");
        } else {
            ESP_LOGW(TAG, "CAL_DONE from unknown arm role=%u", position);
            oled_status_post("CAL ERROR", "Unknown arm:%u", position);
            return;
        }
        if (s_picker_cal_done && s_feeder_cal_done) {
            start_feeder_task();
        }
        return;
    }
    if (type == FEEDER_EVT_PLACED) {
        if (s_workflow_state != WORKFLOW_WAIT_FEEDER ||
            position != s_pending_position || color != s_pending_color) {
            ESP_LOGW(TAG, "Unexpected feeder PLACED: position=%u color=%u", position, color);
            oled_status_post("FEED ERROR", "Unexpected P%u", position);
            return;
        }
        conveyor_set_running(true);
        s_workflow_state = WORKFLOW_WAIT_OPENMV_COLOR;
        oled_status_post("WAIT OPENMV", "Block P%u placed", position);
        ESP_LOGI(TAG, "Feeder placed block; conveyor started, waiting for OpenMV");
        return;
    }
    if (type != WORKFLOW_EVT_PICK_DONE || s_workflow_state != WORKFLOW_WAIT_PICKER ||
        position != s_pending_position || color != s_pending_color) {
        return;
    }
    uint32_t *count = color_count_member(&s_color_counts[position - 1], (openmv_color_t)color);
    if (count != NULL) {
        ++(*count);
    }
    s_position_complete[position - 1] = true;
    oled_status_post("PICK DONE", "Position %u done", position);
    ESP_LOGI(TAG, "Master completed pick and placement at position %u", position);
    if (workflow_finished()) {
        conveyor_set_running(false);
        send_workflow(WORKFLOW_CMD_RECOVER, 0, 0);
        ESP_ERROR_CHECK(display_send_text("page(over);\r\n"));
        oled_status_post("TASK COMPLETE", "All %u blocks OK", s_task_item_count);
        memset(&s_task, 0, sizeof(s_task));
        for (uint8_t i = 0; i < 4; ++i) {
            s_task.position_color[i] = OPENMV_COLOR_UNKNOWN;
        }
        memset(s_position_complete, 0, sizeof(s_position_complete));
        s_task_item_count = 0;
        s_picker_cal_done = false;
        s_feeder_cal_done = false;
        s_workflow_state = WORKFLOW_IDLE;
    } else {
        request_next_feeder_block();
    }
}

static bool parse_uint32_argument(const char *text, uint32_t min_value,
                                  uint32_t max_value, uint32_t *output)
{
    if (text == NULL || *text == '\0') {
        return false;
    }

    char *end = NULL;
    const unsigned long value = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || value < min_value || value > max_value) {
        return false;
    }

    *output = (uint32_t)value;
    return true;
}

static void claw_motor_task(void *arg)
{
    (void)arg;

    while (true) {
        const claw_state_t state = s_claw_state;

        if (state == CLAW_OPENING) {
            if (s_open_steps_remaining > 0) {
                uln2003_step(OPEN_DIRECTION);
                --s_open_steps_remaining;
            } else {
                s_claw_state = CLAW_IDLE;
                uln2003_release();
                ESP_LOGI(TAG, "Open complete");
                oled_status_post("CLAW DONE", "Open complete");
            }
        } else if (state == CLAW_CLOSING) {
            uln2003_step(CLOSE_DIRECTION);
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

static void print_pin_map(void)
{
    printf("\nGPIO pin map:\n");
    printf("  ULN2003 stepper : IN1=GPIO3, IN2=GPIO4, IN3=GPIO5, IN4=GPIO6\n");
    printf("  Conveyor relay  : GPIO8 (HIGH=run, LOW=stop)\n");
    printf("  OpenMV UART1    : RX=GPIO15, TX=GPIO16\n");
    printf("  Display UART2   : RX=GPIO17, TX=GPIO18\n");
    printf("  OLED I2C        : SCL=GPIO40, SDA=GPIO41\n");
    printf("  MG90D Servo PWM : GPIO7 (50 Hz, 500-2500 us)\n");
    printf("  HC-SR05 Ultrason: TRIG=GPIO1, ECHO=GPIO2\n\n");
}

static void print_status(void)
{
    const char *state_text = "idle";
    if (s_claw_state == CLAW_OPENING) {
        state_text = "opening";
    } else if (s_claw_state == CLAW_CLOSING) {
        state_text = "closing";
    }

    printf("\nClaw status:\n");
    printf("  state           : %s\n", state_text);
    printf("  open steps      : %lu half-steps\n", (unsigned long)s_open_steps);
    printf("  step delay      : %lu us\n", (unsigned long)s_step_delay_us);
    printf("  close behavior  : runs continuously until open/stop\n\n");
    printf("  conveyor        : %s\n\n", s_conveyor_running ? "running" : "stopped");
}

static int cmd_open(int argc, char **argv)
{
    uint32_t steps = s_open_steps;

    if (argc > 2 || (argc == 2 &&
                     !parse_uint32_argument(argv[1], 1U, MAX_OPEN_STEPS, &steps))) {
        printf("Usage: open [1-%u]\n", MAX_OPEN_STEPS);
        return 1;
    }

    s_open_steps_remaining = steps;
    s_claw_state = CLAW_OPENING;
    oled_status_post("CLAW OPEN", "%lu half-steps", (unsigned long)steps);
    printf("Opening claw outward for %lu half-steps.\n", (unsigned long)steps);
    return 0;
}

static int cmd_close(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    s_claw_state = CLAW_CLOSING;
    oled_status_post("CLAW CLOSE", "Continuous run");
    printf("Closing claw inward continuously. Type 'open' or 'stop' to change state.\n");
    return 0;
}

static esp_err_t handle_wireless_command(uint8_t command)
{
    if (command == CLAW_CMD_OPEN) {
        s_open_steps_remaining = DEFAULT_OPEN_STEPS;
        s_claw_state = CLAW_OPENING;
        oled_status_post("CLAW OPEN", "%u half-steps", DEFAULT_OPEN_STEPS);
        ESP_LOGI(TAG, "Wireless OPEN: %lu half-steps",
                 (unsigned long)DEFAULT_OPEN_STEPS);
        return ESP_OK;
    }
    if (command == CLAW_CMD_CLOSE) {
        s_open_steps_remaining = 0;
        s_claw_state = CLAW_CLOSING;
        oled_status_post("CLAW CLOSE", "Wireless command");
        ESP_LOGI(TAG, "Wireless CLOSE: motor running inward");
        return ESP_OK;
    }
    if (command == CLAW_CMD_STOP) {
        s_claw_state = CLAW_IDLE;
        s_open_steps_remaining = 0;
        uln2003_release();
        ESP_LOGI(TAG, "Wireless STOP: motor stopped and outputs released");
        oled_status_post("CLAW STOP", "Outputs released");
        return ESP_OK;
    }
    if (command == CLAW_CMD_SERVO_GRAB) {
        servo_set_angle(FEEDER_GRIPPER_GRAB_ANGLE);
        oled_status_post("SERVO GRAB", "Angle:%u deg", FEEDER_GRIPPER_GRAB_ANGLE);
        ESP_LOGI(TAG, "Wireless feeder gripper GRAB: MG90D=%u degrees",
                 FEEDER_GRIPPER_GRAB_ANGLE);
        return ESP_OK;
    }
    if (command == CLAW_CMD_SERVO_RELEASE) {
        servo_set_angle(FEEDER_GRIPPER_RELEASE_ANGLE);
        oled_status_post("SERVO RELEASE", "Angle:%u deg", FEEDER_GRIPPER_RELEASE_ANGLE);
        ESP_LOGI(TAG, "Wireless feeder gripper RELEASE: MG90D=%u degrees",
                 FEEDER_GRIPPER_RELEASE_ANGLE);
        return ESP_OK;
    }
    return ESP_ERR_INVALID_ARG;
}

static int cmd_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    s_claw_state = CLAW_IDLE;
    s_open_steps_remaining = 0;
    uln2003_release();
    oled_status_post("CLAW STOP", "Console command");
    printf("Motor stopped and ULN2003 outputs released.\n");
    return 0;
}

static int cmd_conveyor(int argc, char **argv)
{
    if (argc != 2 || (strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0)) {
        printf("Usage: conveyor <on|off>\n");
        return 1;
    }
    conveyor_set_running(strcmp(argv[1], "on") == 0);
    return 0;
}

static int cmd_servo(int argc, char **argv)
{
    uint32_t angle = 0;
    if (argc != 2 ||
        !parse_uint32_argument(argv[1], SERVO_MIN_ANGLE, SERVO_MAX_ANGLE, &angle)) {
        printf("Usage: servo <0-%u>\n", SERVO_MAX_ANGLE);
        return 1;
    }
    servo_set_angle((uint8_t)angle);
    oled_status_post("SERVO", "Angle:%lu deg", (unsigned long)angle);
    printf("Servo set to %lu degrees.\n", (unsigned long)angle);
    return 0;
}

static int cmd_servopulse(int argc, char **argv)
{
    uint32_t pulse_us = 0;
    if (argc != 2 ||
        !parse_uint32_argument(argv[1], SERVO_MIN_PULSE_US,
                               SERVO_MAX_PULSE_US, &pulse_us)) {
        printf("Usage: servopulse <%u-%u>\n",
               SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
        return 1;
    }

    const esp_err_t ret = servo_set_pulse_us((uint16_t)pulse_us);
    if (ret != ESP_OK) {
        printf("Servo PWM write failed: %s\n", esp_err_to_name(ret));
        return 1;
    }
    printf("GPIO%d now outputs %lu us pulses at 50 Hz.\n",
           SERVO_GPIO, (unsigned long)pulse_us);
    return 0;
}

static int cmd_mg90dtest(int argc, char **argv)
{
    uint32_t cycles = 1;
    if (argc > 2 || (argc == 2 &&
        !parse_uint32_argument(argv[1], 1U, MG90D_TEST_MAX_CYCLES, &cycles))) {
        printf("Usage: mg90dtest [1-%u]\n", MG90D_TEST_MAX_CYCLES);
        return 1;
    }
    if (!s_servo_ready) {
        printf("MG90D test unavailable: servo initialization failed.\n");
        oled_status_post("MG90D ERROR", "PWM not ready");
        return 1;
    }
    if (s_workflow_state != WORKFLOW_IDLE) {
        printf("MG90D test refused: automatic workflow is running.\n");
        oled_status_post("MG90D BUSY", "Workflow running");
        return 1;
    }

    /* Use conventional, clearly separated RC-servo pulses.  Direct pulse
     * writes deliberately bypass the asynchronous angle slew task. */
    static const uint16_t test_pulses_us[] = {1000U, 1500U, 2000U, 1500U, 1000U};
    printf("\nMG90D test: GPIO%d, 50 Hz, 500-2500 us, cycles=%lu, hold=%u ms\n",
           SERVO_GPIO, (unsigned long)cycles, MG90D_TEST_SETTLE_MS);
    printf("Direct pulse test: 1000 -> 1500 -> 2000 -> 1500 -> 1000 us\n");

    for (uint32_t cycle = 0; cycle < cycles; ++cycle) {
        for (size_t i = 0;
             i < sizeof(test_pulses_us) / sizeof(test_pulses_us[0]); ++i) {
            const uint16_t pulse_us = test_pulses_us[i];
            const esp_err_t ret = servo_set_pulse_us(pulse_us);
            printf("[cycle %lu/%lu] pulse=%4u us, PWM=%s\n",
                   (unsigned long)(cycle + 1U), (unsigned long)cycles,
                   pulse_us, esp_err_to_name(ret));
            oled_status_post("MG90D TEST", "C:%lu/%lu P:%u",
                             (unsigned long)(cycle + 1U),
                             (unsigned long)cycles, pulse_us);
            if (ret != ESP_OK) {
                oled_status_post("MG90D ERROR", "%s", esp_err_to_name(ret));
                return 1;
            }
            vTaskDelay(pdMS_TO_TICKS(MG90D_TEST_SETTLE_MS));
        }
    }

    /* Leave the feeder gripper released after a bench test. */
    servo_set_angle(FEEDER_GRIPPER_RELEASE_ANGLE);
    printf("MG90D test complete; final angle=%u degrees (release).\n\n",
           FEEDER_GRIPPER_RELEASE_ANGLE);
    oled_status_post("MG90D PASS", "Final:%u release",
                     FEEDER_GRIPPER_RELEASE_ANGLE);
    return 0;
}

static int cmd_distance(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    uint32_t distance_cm = 0;
    const esp_err_t ret = ultrasonic_get_distance(&distance_cm);
    if (ret == ESP_OK) {
        printf("Distance: %lu cm\n", (unsigned long)distance_cm);
        oled_status_post("DISTANCE", "%lu cm", (unsigned long)distance_cm);
    } else {
        printf("Distance: out of range or timeout\n");
        oled_status_post("DIST ERROR", "Timeout/range");
    }
    return 0;
}

static int cmd_hc04test(int argc, char **argv)
{
    uint32_t samples = 10;
    if (argc > 2 || (argc == 2 &&
        !parse_uint32_argument(argv[1], 1U, 100U, &samples))) {
        printf("Usage: hc04test [1-100]\n");
        return 1;
    }
    if (s_workflow_state != WORKFLOW_IDLE) {
        printf("HC-SR04 test refused: automatic workflow is running.\n");
        oled_status_post("HC04 BUSY", "Stop workflow first");
        return 1;
    }

    uint32_t valid = 0;
    uint32_t min_cm = UINT32_MAX;
    uint32_t max_cm = 0;
    uint64_t total_cm = 0;

    printf("\nHC-SR04 test: TRIG=GPIO%d ECHO=GPIO%d, samples=%lu\n",
           ULTRASONIC_TRIG_GPIO, ULTRASONIC_ECHO_GPIO,
           (unsigned long)samples);
    printf("Keep the target stable and within the sensor range.\n");

    for (uint32_t i = 0; i < samples; ++i) {
        uint32_t distance_cm = 0;
        const esp_err_t err = ultrasonic_get_distance(&distance_cm);
        if (err == ESP_OK) {
            ++valid;
            total_cm += distance_cm;
            if (distance_cm < min_cm) {
                min_cm = distance_cm;
            }
            if (distance_cm > max_cm) {
                max_cm = distance_cm;
            }
            printf("[%3lu/%3lu] %4lu cm  OK\n", (unsigned long)(i + 1U),
                   (unsigned long)samples, (unsigned long)distance_cm);
            oled_status_post("HC04 TEST", "%lu/%lu %lucm",
                             (unsigned long)(i + 1U), (unsigned long)samples,
                             (unsigned long)distance_cm);
        } else {
            printf("[%3lu/%3lu] ---- cm  %s\n", (unsigned long)(i + 1U),
                   (unsigned long)samples, esp_err_to_name(err));
            oled_status_post("HC04 TEST", "%lu/%lu timeout",
                             (unsigned long)(i + 1U), (unsigned long)samples);
        }
        if (i + 1U < samples) {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    if (valid == 0) {
        printf("Result: FAIL, no valid echo in %lu samples.\n\n",
               (unsigned long)samples);
        oled_status_post("HC04 FAIL", "No valid echo");
        return 1;
    }

    const uint32_t average_cm = (uint32_t)(total_cm / valid);
    printf("Result: %lu/%lu valid, min=%lu cm, max=%lu cm, avg=%lu cm\n\n",
           (unsigned long)valid, (unsigned long)samples,
           (unsigned long)min_cm, (unsigned long)max_cm,
           (unsigned long)average_cm);
    oled_status_post(valid == samples ? "HC04 PASS" : "HC04 PARTIAL",
                     "V:%lu Avg:%lucm", (unsigned long)valid,
                     (unsigned long)average_cm);
    return valid == samples ? 0 : 1;
}

static int cmd_positiontest(int argc, char **argv)
{
    uint32_t timeout_seconds = 30;
    if (argc > 2 || (argc == 2 &&
        !parse_uint32_argument(argv[1], 1U, 300U, &timeout_seconds))) {
        printf("Usage: positiontest [timeout_seconds:1-300]\n");
        return 1;
    }
    if (s_workflow_state != WORKFLOW_IDLE) {
        printf("Position test refused: workflow is running.\n");
        oled_status_post("POS TEST BUSY", "Workflow running");
        return 1;
    }

    s_workflow_state = WORKFLOW_POSITION_TEST;
    uint8_t consecutive_hits = 0;
    uint32_t poll_count = 0;
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_seconds * 1000U);

    printf("\nPosition calibration test\n");
    printf("Conveyor HIGH; waiting for 3 readings <= %u cm (timeout %lu s).\n",
           OBJECT_DETECT_DISTANCE_CM, (unsigned long)timeout_seconds);
    conveyor_set_running(true);
    oled_status_post("POS TEST", "Waiting object");

    while ((xTaskGetTickCount() - start_tick) < timeout_ticks) {
        uint32_t distance_cm = UINT32_MAX;
        const esp_err_t err = ultrasonic_get_distance(&distance_cm);
        if (err == ESP_OK && distance_cm <= OBJECT_DETECT_DISTANCE_CM) {
            if (consecutive_hits < OBJECT_DETECT_SAMPLES) {
                ++consecutive_hits;
            }
        } else {
            consecutive_hits = 0;
        }

        if (err == ESP_OK) {
            if ((poll_count++ % 5U) == 0U || consecutive_hits > 0) {
                printf("Distance=%lu cm, hit=%u/%u\n",
                       (unsigned long)distance_cm, consecutive_hits,
                       OBJECT_DETECT_SAMPLES);
            }
            oled_status_post("POS TEST", "D:%lucm Hit:%u/%u",
                             (unsigned long)distance_cm, consecutive_hits,
                             OBJECT_DETECT_SAMPLES);
        } else {
            if ((poll_count++ % 5U) == 0U) {
                printf("Distance timeout; waiting...\n");
            }
            oled_status_post("POS TEST", "D:-- Hit:0/%u",
                             OBJECT_DETECT_SAMPLES);
        }

        if (consecutive_hits >= OBJECT_DETECT_SAMPLES) {
            printf("Object detected at %lu cm; moving for %u ms more.\n",
                   (unsigned long)distance_cm, CONVEYOR_SETTLE_MS);
            oled_status_post("POS DETECTED", "Move %u ms", CONVEYOR_SETTLE_MS);
            vTaskDelay(pdMS_TO_TICKS(CONVEYOR_SETTLE_MS));
            conveyor_set_running(false);
            s_workflow_state = WORKFLOW_IDLE;
            printf("Conveyor LOW. Mark this as the calibrated pick position.\n\n");
            oled_status_post("POS TEST DONE", "Conveyor stopped");
            return 0;
        }

        vTaskDelay(pdMS_TO_TICKS(ULTRASONIC_POLL_MS));
    }

    conveyor_set_running(false);
    s_workflow_state = WORKFLOW_IDLE;
    printf("Position test timed out; conveyor forced LOW.\n\n");
    oled_status_post("POS TIMEOUT", "Conveyor stopped");
    return 1;
}

static int cmd_oledtest(int argc, char **argv)
{
    (void)argv;
    if (argc != 1) {
        printf("Usage: oledtest\n");
        return 1;
    }
    if (s_oled_status_queue == NULL) {
        printf("OLED test unavailable: OLED initialization failed (code 0x%X: %s).\n",
               s_oled_init_err, esp_err_to_name(s_oled_init_err));
        printf("Possible causes:\n");
        if (s_oled_init_err == ESP_ERR_TIMEOUT) {
            printf("  I2C mutex timeout during SSD1306 init sequence.\n");
        }
        printf("  - OLED module not connected to GPIO40 (SCL) / GPIO41 (SDA)\n");
        printf("  - Missing external 2.2k-10k pull-up resistors on SDA/SCL\n");
        printf("  - Wrong I2C address (0x3C vs 0x3D) — check DC pin on module\n");
        printf("  - OLED module not powered (VCC=3.3V, GND)\n");
        printf("  - I2C bus conflict with another peripheral\n");
        return 1;
    }

    oled_status_t test_pattern = {
        .step = "OLED TEST 128x64",
        .detail = "0123456789ABCDEF",
        .target = "SDA41 SCL40 I2C",
    };
    snprintf(test_pattern.io, sizeof(test_pattern.io), "ADDR 0x%02X PASS",
             oled_get_address());
    (void)xQueueOverwrite(s_oled_status_queue, &test_pattern);
    printf("OLED test pattern queued. Check all four rows on the display:\n");
    printf("  OLED TEST 128x64\n  0123456789ABCDEF\n");
    printf("  SDA41 SCL40 I2C\n  ADDR 0x%02X PASS\n\n", oled_get_address());
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    print_status();
    return 0;
}

static int cmd_pins(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    print_pin_map();
    return 0;
}

static int cmd_steps(int argc, char **argv)
{
    uint32_t value = 0;
    if (argc != 2 || !parse_uint32_argument(argv[1], 1U, MAX_OPEN_STEPS, &value)) {
        printf("Usage: steps <1-%u>\n", MAX_OPEN_STEPS);
        return 1;
    }

    s_open_steps = value;
    printf("Default open distance set to %lu half-steps.\n", (unsigned long)value);
    return 0;
}

static int cmd_speed(int argc, char **argv)
{
    uint32_t value = 0;
    if (argc != 2 ||
        !parse_uint32_argument(argv[1], MIN_STEP_DELAY_US, MAX_STEP_DELAY_US, &value)) {
        printf("Usage: speed <%u-%u>\n", MIN_STEP_DELAY_US, MAX_STEP_DELAY_US);
        return 1;
    }

    s_step_delay_us = value;
    printf("Step delay set to %lu us.\n", (unsigned long)value);
    return 0;
}

static void register_command(const char *name, const char *help,
                             const char *hint, esp_console_cmd_func_t func)
{
    const esp_console_cmd_t command = {
        .command = name,
        .help = help,
        .hint = hint,
        .func = func,
        .argtable = NULL,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&command));
}

static void register_claw_commands(void)
{
    ESP_ERROR_CHECK(esp_console_register_help_command());

    register_command("open", "Open the claw outward for the configured distance", "[steps]", cmd_open);
    register_command("close", "Close the claw inward continuously", NULL, cmd_close);
    register_command("stop", "Stop the motor and release all ULN2003 outputs", NULL, cmd_stop);
    register_command("status", "Show claw state and parameters", NULL, cmd_status);
    register_command("pins", "Show ULN2003 GPIO pin map", NULL, cmd_pins);
    register_command("steps", "Set default open distance in half-steps", "<steps>", cmd_steps);
    register_command("speed", "Set half-step delay in microseconds", "<microseconds>", cmd_speed);
    register_command("conveyor", "Set conveyor relay: on=HIGH, off=LOW", "<on|off>", cmd_conveyor);
    register_command("servo", "Set MG90D servo angle", "<0-180>", cmd_servo);
    register_command("servopulse", "Immediately set MG90D pulse width", "<500-2500>", cmd_servopulse);
    register_command("mg90dtest", "Direct MG90D 1000/1500/2000 us test", "[cycles]", cmd_mg90dtest);
    register_command("distance", "Read HC-SR05 ultrasonic distance (cm)", NULL, cmd_distance);
    register_command("hc04test", "Test HC-SR04 repeatedly and print statistics", "[samples]", cmd_hc04test);
    register_command("positiontest", "Run conveyor until object plus 1.5 s for pick calibration", "[timeout_s]", cmd_positiontest);
    register_command("oledtest", "Show a four-row SSD1306 OLED test pattern", NULL, cmd_oledtest);
}

void app_main(void)
{
    esp_err_t nvs_result = nvs_flash_init();
    if (nvs_result == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_result);
    ESP_ERROR_CHECK(configure_output_pins());

    /* Initialize I2C OLED display */
    s_oled_init_err = oled_init();
    if (s_oled_init_err == ESP_OK) {
        s_oled_init_err = oled_status_start();
        if (s_oled_init_err == ESP_OK) {
            oled_status_post("BOOT", "OLED I2C ready");
        } else {
            ESP_LOGW(TAG, "OLED status task failed: %s", esp_err_to_name(s_oled_init_err));
        }
    }

    /* Initialize MG90D position servo. */
    oled_status_post("SERVO INIT", "Starting PWM");
    esp_err_t servo_err = servo_init();
    s_servo_ready = (servo_err == ESP_OK);
    if (servo_err != ESP_OK) {
        ESP_LOGW(TAG, "Servo init failed: %s — continuing without servo",
                 esp_err_to_name(servo_err));
        oled_status_post("SERVO ERROR", "%s", esp_err_to_name(servo_err));
    } else {
        oled_status_post("SERVO OK", "GPIO7 ready");
    }

    /* Initialize HC-SR05 ultrasonic sensor */
    oled_status_post("SONAR INIT", "GPIO1/2");
    esp_err_t ultrasonic_err = ultrasonic_init();
    if (ultrasonic_err != ESP_OK) {
        ESP_LOGW(TAG, "Ultrasonic init failed: %s — continuing without ultrasonic",
                 esp_err_to_name(ultrasonic_err));
        oled_status_post("SONAR ERROR", "%s", esp_err_to_name(ultrasonic_err));
    } else {
        oled_status_post("SONAR OK", "Sensor ready");
    }
    if (s_oled_init_err != ESP_OK) {
        ESP_LOGW(TAG, "OLED init failed: %s — continuing without OLED",
                 esp_err_to_name(s_oled_init_err));
    }

    oled_status_post("ESPNOW INIT", "Channel 1");
    const esp_err_t espnow_err = espnow_slave_init(handle_wireless_command);
    if (espnow_err != ESP_OK) {
        oled_status_post("ESPNOW ERROR", "%s", esp_err_to_name(espnow_err));
    }
    ESP_ERROR_CHECK(espnow_err);
    espnow_slave_set_workflow_handler(handle_master_workflow_event);
    oled_status_post("UART INIT", "OpenMV/display");
    const esp_err_t comms_err = external_comms_init(handle_openmv_color,
                                                     handle_display_task);
    if (comms_err != ESP_OK) {
        oled_status_post("UART ERROR", "%s", esp_err_to_name(comms_err));
    }
    ESP_ERROR_CHECK(comms_err);
    oled_status_post("WAIT TASK", "System ready");

    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    ESP_LOGI(TAG, "ULN2003 GPIO initialized");
    ESP_LOGI(TAG, "Waiting for serial display signal on UART2 (GPIO17 RX)");
    printf("\nESP32-S3 ULN2003 + 28BYJ-48 claw controller\n");
    printf("ESP-NOW slave: CLOSE=1, OPEN=2, STOP=3, SERVO_GRAB=4, "
           "SERVO_RELEASE=5, channel=1\n");
    printf("Commands: open, close, stop, conveyor, servo, servopulse, mg90dtest, distance, hc04test, positiontest, oledtest, status, pins, steps, speed, help\n");
    printf("Note: if open/close direction is reversed, swap OPEN_DIRECTION and CLOSE_DIRECTION in main.c.\n");
    print_pin_map();
    print_status();

    xTaskCreate(claw_motor_task, "claw_motor", 2048, NULL, 1, NULL);
    if (xTaskCreate(ultrasonic_monitor_task, "ultrasonic_monitor", 3072,
                    NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Cannot create ultrasonic monitor task");
        return;
    }
    register_claw_commands();

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = PROMPT_STR;
    repl_config.max_cmdline_length = 64;
    repl_config.max_cmdline_args = 3;
    repl_config.history_save_path = NULL;

#if defined(CONFIG_ESP_CONSOLE_UART_DEFAULT) || defined(CONFIG_ESP_CONSOLE_UART_CUSTOM)
    esp_console_dev_uart_config_t hw_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&hw_config, &repl_config, &repl));
#elif defined(CONFIG_ESP_CONSOLE_USB_CDC)
    esp_console_dev_usb_cdc_config_t hw_config = ESP_CONSOLE_DEV_CDC_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_cdc(&hw_config, &repl_config, &repl));
#elif defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
    esp_console_dev_usb_serial_jtag_config_t hw_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl));
#else
#error Unsupported console type
#endif

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
