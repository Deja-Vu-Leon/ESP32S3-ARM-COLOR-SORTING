#pragma once

#include <stdint.h>

#include "esp_err.h"

/* HC-SR05 pin assignment */
#define ULTRASONIC_TRIG_GPIO GPIO_NUM_1
#define ULTRASONIC_ECHO_GPIO GPIO_NUM_2

/* Measurement limits */
#define ULTRASONIC_MAX_DISTANCE_CM 400U
#define ULTRASONIC_TIMEOUT_US      30000U /* ~5 m round-trip guard */

/**
 * @brief Initialize TRIG (output) and ECHO (input) GPIOs for the HC-SR05.
 *
 * @return ESP_OK on success, otherwise an error code.
 */
esp_err_t ultrasonic_init(void);

/**
 * @brief Trigger a single measurement and return the distance.
 *
 * This function blocks for the duration of the echo pulse (up to ~30 ms).
 * Do NOT call from a high-priority ISR or time-critical task.
 *
 * @param[out] distance_cm  Measured distance in centimetres (0–400).
 *                          Set to UINT32_MAX on timeout / out-of-range.
 *
 * @return ESP_OK on success, ESP_ERR_TIMEOUT if no echo received within
 *         the guard window.
 */
esp_err_t ultrasonic_get_distance(uint32_t *distance_cm);
