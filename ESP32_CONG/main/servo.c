#include "servo.h"

#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/gpio_types.h"

static const char *TAG = "SERVO";

#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0
#define LEDC_RESOLUTION_BIT LEDC_TIMER_14_BIT
#define LEDC_FREQ_HZ        50U
#define LEDC_DUTY_STEPS     (1U << 14U)
#define SERVO_PERIOD_US     (1000000U / LEDC_FREQ_HZ)

/* MG90D is a digital servo whose internal MCU needs ~300-600 ms after the
 * first valid PWM frame to lock on and start responding.  Without this pause
 * the servo may ignore angle commands entirely. */
#define SERVO_POWER_ON_DELAY_MS 600U

#define SERVO_START_ANGLE   90U
#define SERVO_SLEW_STEP_MS  10U

static bool s_initialized = false;
static volatile uint8_t s_current_angle = SERVO_START_ANGLE;
static volatile uint8_t s_target_angle = SERVO_START_ANGLE;
static TaskHandle_t s_motion_task = NULL;

static uint32_t pulse_us_to_duty(uint16_t pulse_us)
{
    return ((uint32_t)pulse_us * LEDC_DUTY_STEPS) / SERVO_PERIOD_US;
}

static uint16_t angle_to_pulse_us(uint8_t angle)
{
    if (angle > SERVO_MAX_ANGLE) {
        angle = SERVO_MAX_ANGLE;
    }

    const uint32_t pulse_range_us = SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US;
    return (uint16_t)(SERVO_MIN_PULSE_US +
                      (uint32_t)angle * pulse_range_us / SERVO_MAX_ANGLE);
}

static esp_err_t apply_pulse_us(uint16_t pulse_us)
{
    const uint32_t duty = pulse_us_to_duty(pulse_us);
    esp_err_t ret = ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty);
    if (ret == ESP_OK) {
        ret = ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PWM update failed: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "PWM GPIO%d: pulse=%u us, duty=%lu/%u",
                 SERVO_GPIO, pulse_us, (unsigned long)duty, LEDC_DUTY_STEPS);
    }
    return ret;
}

static esp_err_t apply_angle(uint8_t angle)
{
    return apply_pulse_us(angle_to_pulse_us(angle));
}

static void servo_motion_task(void *arg)
{
    (void)arg;
    while (true) {
        const uint8_t target = s_target_angle;
        uint8_t current = s_current_angle;

        if (current < target) {
            ++current;
        } else if (current > target) {
            --current;
        }

        if (current != s_current_angle) {
            apply_angle(current);
            s_current_angle = current;
        }
        vTaskDelay(pdMS_TO_TICKS(SERVO_SLEW_STEP_MS));
    }
}

esp_err_t servo_init(void)
{
    if (s_initialized) {
        ESP_LOGW(TAG, "Servo already initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing MG90D on GPIO%d at %u Hz", SERVO_GPIO,
             LEDC_FREQ_HZ);

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = LEDC_RESOLUTION_BIT,
        .timer_num = LEDC_TIMER,
        .freq_hz = LEDC_FREQ_HZ,
        .clk_cfg = LEDC_USE_APB_CLK,
        .deconfigure = false,
    };
    esp_err_t ret = ledc_timer_config(&timer_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC timer config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    const ledc_channel_config_t channel_cfg = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER,
        .duty = pulse_us_to_duty(angle_to_pulse_us(SERVO_START_ANGLE)),
        .hpoint = 0,
        .flags = {.output_invert = 0},
    };
    ret = ledc_channel_config(&channel_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC channel config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_current_angle = SERVO_START_ANGLE;
    s_target_angle = SERVO_START_ANGLE;

    /* Give the MG90D internal MCU time to power up and lock onto the 50 Hz
     * PWM frame.  Without this delay the servo will ignore the first angle
     * commands and appear completely unresponsive. */
    ESP_LOGI(TAG, "Waiting %u ms for MG90D power-on lock...",
             SERVO_POWER_ON_DELAY_MS);
    vTaskDelay(pdMS_TO_TICKS(SERVO_POWER_ON_DELAY_MS));

    if (xTaskCreate(servo_motion_task, "servo_motion", 2048, NULL, 3,
                    &s_motion_task) != pdPASS) {
        (void)ledc_stop(LEDC_MODE, LEDC_CHANNEL, 0);
        ESP_LOGE(TAG, "Cannot create servo motion task");
        return ESP_ERR_NO_MEM;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "MG90D ready at %u degrees, pulse=%u-%u us (centre=1500 us)",
             SERVO_START_ANGLE, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
    return ESP_OK;
}

void servo_set_angle(uint8_t angle)
{
    if (!s_initialized) {
        ESP_LOGW(TAG, "Servo not initialized; call servo_init() first");
        return;
    }
    if (angle > SERVO_MAX_ANGLE) {
        angle = SERVO_MAX_ANGLE;
    }
    s_target_angle = angle;
}

esp_err_t servo_set_pulse_us(uint16_t pulse_us)
{
    if (!s_initialized) {
        ESP_LOGE(TAG, "Servo not initialized; cannot output diagnostic pulse");
        return ESP_ERR_INVALID_STATE;
    }
    if (pulse_us < SERVO_MIN_PULSE_US) {
        pulse_us = SERVO_MIN_PULSE_US;
    } else if (pulse_us > SERVO_MAX_PULSE_US) {
        pulse_us = SERVO_MAX_PULSE_US;
    }

    /* Prevent the slew task from overwriting the diagnostic pulse. */
    if (s_motion_task != NULL) {
        vTaskSuspend(s_motion_task);
    }
    const esp_err_t ret = apply_pulse_us(pulse_us);
    const uint32_t pulse_range_us = SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US;
    const uint8_t equivalent_angle = (uint8_t)(
        ((uint32_t)(pulse_us - SERVO_MIN_PULSE_US) * SERVO_MAX_ANGLE) /
        pulse_range_us);
    s_current_angle = equivalent_angle;
    s_target_angle = equivalent_angle;
    if (s_motion_task != NULL) {
        vTaskResume(s_motion_task);
    }
    return ret;
}

void servo_reset(void)
{
    servo_set_angle(SERVO_START_ANGLE);
}

void servo_deinit(void)
{
    if (!s_initialized) {
        return;
    }

    s_initialized = false;
    if (s_motion_task != NULL) {
        vTaskDelete(s_motion_task);
        s_motion_task = NULL;
    }
    (void)ledc_stop(LEDC_MODE, LEDC_CHANNEL, 0);
    ESP_LOGI(TAG, "Servo PWM stopped");
}
