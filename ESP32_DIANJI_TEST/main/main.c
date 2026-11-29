#include <stdbool.h>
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
#define COLOR_TRANSPORT_DELAY_MS 5000U
#define COLOR_QUEUE_LENGTH 16U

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
static QueueHandle_t s_color_queue;
static display_task_t s_task;
static bool s_position_complete[4];
static uint8_t s_pending_position;
static openmv_color_t s_pending_color;

typedef enum {
    WORKFLOW_IDLE,
    WORKFLOW_WAIT_OPENMV_OK,
    WORKFLOW_CLASSIFYING,
    WORKFLOW_TRANSPORTING,
    WORKFLOW_WAIT_MASTER_PICK,
} workflow_state_t;
static volatile workflow_state_t s_workflow_state = WORKFLOW_IDLE;

typedef struct {
    openmv_color_t color;
    uint8_t position;
    uint32_t generation;
} color_event_t;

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

static void handle_openmv_color(openmv_color_t color)
{
    static const char *color_names[] = {"RED", "GREEN", "BLUE", "GRAY"};

    if (color == OPENMV_COMMAND_OK) {
        printf("Received OpenMV OK command\n");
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
        return;
    }
    if (s_workflow_state != WORKFLOW_CLASSIFYING) {
        return;
    }
    uint8_t position = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        if (!s_position_complete[i] && s_task.position_color[i] == color) {
            position = i + 1;
            break;
        }
    }
    if (position == 0) {
        ESP_LOGI(TAG, "Color is not required or has already been collected");
        return;
    }
    const color_event_t event = {
        .color = color,
        .position = position,
        .generation = 0,
    };
    if (xQueueSend(s_color_queue, &event, 0) != pdPASS) {
        ESP_LOGW(TAG, "Color queue full; item ignored");
    } else {
        s_workflow_state = WORKFLOW_TRANSPORTING;
    }
}

static void handle_display_task(const display_task_t *task)
{
    static const char *color_names[] = {"RED", "GREEN", "BLUE", "GRAY", "UNKNOW"};
    printf("串口屏OK\n");
    for (uint8_t position = 0; position < 4; ++position) {
        const openmv_color_t color = task->position_color[position];
        printf("  Position %u: %s\n", position + 1, color_names[color]);
    }
    if (s_workflow_state != WORKFLOW_IDLE) {
        ESP_LOGW(TAG, "A workflow is already running; display task ignored");
        return;
    }
    s_task = *task;
    memset(s_position_complete, 0, sizeof(s_position_complete));
    memset(s_color_counts, 0, sizeof(s_color_counts));
    s_workflow_state = WORKFLOW_CLASSIFYING;
    ESP_ERROR_CHECK(espnow_slave_send_workflow(WORKFLOW_CMD_CAL, 0, 0));
    conveyor_set_running(true);
    ESP_ERROR_CHECK(display_send_text("page(classify);\r\n"));
    ESP_LOGI(TAG, "Task accepted");
}

static void color_transport_task(void *arg)
{
    (void)arg;
    color_event_t event;
    while (xQueueReceive(s_color_queue, &event, portMAX_DELAY) == pdTRUE) {
        const uint8_t position = event.position;
        const openmv_color_t color = event.color;
        if (s_workflow_state != WORKFLOW_TRANSPORTING) {
            continue;
        }
        ESP_LOGI(TAG, "Required color detected at position %u; transporting for 5 seconds", position);
        vTaskDelay(pdMS_TO_TICKS(COLOR_TRANSPORT_DELAY_MS));
        if (s_workflow_state != WORKFLOW_TRANSPORTING) {
            continue;
        }
        conveyor_set_running(false);
        s_pending_position = position;
        s_pending_color = color;
        s_workflow_state = WORKFLOW_WAIT_MASTER_PICK;
        ESP_ERROR_CHECK(espnow_slave_send_workflow(WORKFLOW_CMD_PICK, position, color));
        ESP_LOGI(TAG, "Waiting for master PICK_DONE, position=%u", position);
    }
}

static void handle_master_workflow_event(uint8_t type, uint8_t position, uint8_t color)
{
    if (type != WORKFLOW_EVT_PICK_DONE || s_workflow_state != WORKFLOW_WAIT_MASTER_PICK ||
        position != s_pending_position || color != s_pending_color) {
        return;
    }
    uint32_t *count = color_count_member(&s_color_counts[position - 1], (openmv_color_t)color);
    if (count != NULL) {
        ++(*count);
    }
    s_position_complete[position - 1] = true;
    ESP_LOGI(TAG, "Master completed pick and placement at position %u", position);
    if (workflow_finished()) {
        conveyor_set_running(false);
        ESP_ERROR_CHECK(espnow_slave_send_workflow(WORKFLOW_CMD_RECOVER, 0, 0));
        ESP_ERROR_CHECK(display_send_text("page(over);\r\n"));
        memset(&s_task, 0, sizeof(s_task));
        for (uint8_t i = 0; i < 4; ++i) {
            s_task.position_color[i] = OPENMV_COLOR_UNKNOWN;
        }
        memset(s_position_complete, 0, sizeof(s_position_complete));
        s_workflow_state = WORKFLOW_IDLE;
    } else {
        conveyor_set_running(true);
        s_workflow_state = WORKFLOW_CLASSIFYING;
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
    printf("\nULN2003 pin map:\n");
    printf("  IN1=GPIO3, IN2=GPIO4, IN3=GPIO5, IN4=GPIO6\n\n");
    printf("  Conveyor relay=GPIO8 (HIGH=run, LOW=stop)\n");
    printf("  OpenMV UART1: RX=GPIO15, TX=GPIO16\n");
    printf("  Display UART2: RX=GPIO17, TX=GPIO18\n\n");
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
    printf("Opening claw outward for %lu half-steps.\n", (unsigned long)steps);
    return 0;
}

static int cmd_close(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    s_claw_state = CLAW_CLOSING;
    printf("Closing claw inward continuously. Type 'open' or 'stop' to change state.\n");
    return 0;
}

static esp_err_t handle_wireless_command(uint8_t command)
{
    if (command == CLAW_CMD_OPEN) {
        s_open_steps_remaining = DEFAULT_OPEN_STEPS;
        s_claw_state = CLAW_OPENING;
        ESP_LOGI(TAG, "Wireless OPEN: %lu half-steps",
                 (unsigned long)DEFAULT_OPEN_STEPS);
        return ESP_OK;
    }
    if (command == CLAW_CMD_CLOSE) {
        s_open_steps_remaining = 0;
        s_claw_state = CLAW_CLOSING;
        ESP_LOGI(TAG, "Wireless CLOSE: motor running inward");
        return ESP_OK;
    }
    if (command == CLAW_CMD_STOP) {
        s_claw_state = CLAW_IDLE;
        s_open_steps_remaining = 0;
        uln2003_release();
        ESP_LOGI(TAG, "Wireless STOP: motor stopped and outputs released");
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
    s_color_queue = xQueueCreate(COLOR_QUEUE_LENGTH, sizeof(color_event_t));
    if (s_color_queue == NULL) {
        ESP_LOGE(TAG, "Cannot create color transport queue");
        return;
    }
    ESP_ERROR_CHECK(espnow_slave_init(handle_wireless_command));
    espnow_slave_set_workflow_handler(handle_master_workflow_event);
    ESP_ERROR_CHECK(external_comms_init(handle_openmv_color, handle_display_task));

    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    ESP_LOGI(TAG, "ULN2003 GPIO initialized");
    ESP_LOGI(TAG, "Waiting for serial display signal on UART2 (GPIO17 RX)");
    printf("\nESP32-S3 ULN2003 + 28BYJ-48 claw controller\n");
    printf("ESP-NOW slave: CLOSE=1, OPEN=2, STOP=3, channel=1\n");
    printf("Commands: open, close, stop, conveyor, status, pins, steps, speed, help\n");
    printf("Note: if open/close direction is reversed, swap OPEN_DIRECTION and CLOSE_DIRECTION in main.c.\n");
    print_pin_map();
    print_status();

    xTaskCreate(claw_motor_task, "claw_motor", 2048, NULL, 1, NULL);
    xTaskCreate(color_transport_task, "color_transport", 3072, NULL, 4, NULL);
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
