#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "hal/gpio_types.h"

#define SERVO_GPIO GPIO_NUM_7

/* MG90D position-servo command range.  The previous 1100-1900 us range was
 * too narrow and can be treated as an almost-neutral command by some digital
 * MG90D variants.  Keep 1500 us as the exact centre point. */
#define SERVO_MIN_PULSE_US 500U
#define SERVO_MAX_PULSE_US 2500U

#define SERVO_MIN_ANGLE 0U
#define SERVO_MAX_ANGLE 180U

/* Initialize 50 Hz PWM at the neutral 90-degree position and start the
 * background slew task. */
esp_err_t servo_init(void);

/* Set a target angle. Motion is asynchronous and advances one degree every
 * 10 ms instead of jumping directly to the new position. */
void servo_set_angle(uint8_t angle);

/* Immediately output an exact diagnostic pulse, bypassing the slew task.
 * The pulse is clamped to SERVO_MIN_PULSE_US..SERVO_MAX_PULSE_US. */
esp_err_t servo_set_pulse_us(uint16_t pulse_us);

/* Return gradually to the neutral 90-degree position. */
void servo_reset(void);

/* Stop the motion task and PWM output, removing holding torque. */
void servo_deinit(void);
