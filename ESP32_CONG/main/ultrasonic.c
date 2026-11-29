#include "ultrasonic.h"

#include <stdint.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "hal/gpio_types.h"

static const char *TAG = "ULTRASONIC";

static bool s_initialized = false;

esp_err_t ultrasonic_init(void)
{
    if (s_initialized) {
        ESP_LOGW(TAG, "Ultrasonic already initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing HC-SR05: TRIG=GPIO%d, ECHO=GPIO%d",
             ULTRASONIC_TRIG_GPIO, ULTRASONIC_ECHO_GPIO);

    /* TRIG — output, low by default */
    const gpio_config_t trig_cfg = {
        .pin_bit_mask = (1ULL << ULTRASONIC_TRIG_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    esp_err_t ret = gpio_config(&trig_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TRIG GPIO config failed: %s", esp_err_to_name(ret));
        return ret;
    }
    gpio_set_level(ULTRASONIC_TRIG_GPIO, 0);

    /* ECHO — input */
    const gpio_config_t echo_cfg = {
        .pin_bit_mask = (1ULL << ULTRASONIC_ECHO_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    ret = gpio_config(&echo_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ECHO GPIO config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "HC-SR05 ultrasonic sensor initialized");
    return ESP_OK;
}

/*
 * Blocking pulse-in on a GPIO pin.
 * Returns the pulse width in microseconds, or 0 on timeout.
 */
static uint32_t pulse_in_us(gpio_num_t pin, uint8_t level, uint32_t timeout_us)
{
    const int64_t start = esp_timer_get_time();

    /* Wait for the pin to reach the target level */
    while (gpio_get_level(pin) != level) {
        if ((esp_timer_get_time() - start) >= (int64_t)timeout_us) {
            return 0;
        }
    }

    const int64_t rise_time = esp_timer_get_time();

    /* Wait for the pin to leave the target level */
    while (gpio_get_level(pin) == level) {
        if ((esp_timer_get_time() - start) >= (int64_t)timeout_us) {
            return 0;
        }
    }

    return (uint32_t)(esp_timer_get_time() - rise_time);
}

esp_err_t ultrasonic_get_distance(uint32_t *distance_cm)
{
    if (distance_cm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        ESP_LOGW(TAG, "Ultrasonic not initialized; call ultrasonic_init() first");
        *distance_cm = UINT32_MAX;
        return ESP_ERR_INVALID_STATE;
    }

    /* Send 10 μs HIGH trigger pulse */
    gpio_set_level(ULTRASONIC_TRIG_GPIO, 1);
    esp_rom_delay_us(10);
    gpio_set_level(ULTRASONIC_TRIG_GPIO, 0);

    /* Measure ECHO HIGH pulse width */
    const uint32_t echo_us = pulse_in_us(ULTRASONIC_ECHO_GPIO, 1, ULTRASONIC_TIMEOUT_US);

    if (echo_us == 0) {
        ESP_LOGD(TAG, "No echo - timeout (sensor out of range or disconnected)");
        *distance_cm = UINT32_MAX;
        return ESP_ERR_TIMEOUT;
    }

    /*
     * Speed of sound ≈ 343 m/s = 0.0343 cm/μs at 20 °C.
     * Distance = (pulse_width_us * 0.0343) / 2
     * Integer approximation: distance_cm = (echo_us * 343) / 20000
     * Safer precomputed integer: * 343 / 20000
     */
    const uint32_t dist = (echo_us * 343U) / 20000U;

    if (dist > ULTRASONIC_MAX_DISTANCE_CM) {
        ESP_LOGD(TAG, "Out of range: %lu cm (echo=%lu us)", (unsigned long)dist,
                 (unsigned long)echo_us);
        *distance_cm = UINT32_MAX;
        return ESP_ERR_TIMEOUT;
    }

    *distance_cm = dist;
    return ESP_OK;
}
