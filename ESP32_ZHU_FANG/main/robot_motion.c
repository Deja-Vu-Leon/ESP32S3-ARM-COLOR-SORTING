#include "robot_motion.h"

#include <stdlib.h>

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "robot_config.h"

static SemaphoreHandle_t s_motion_mutex;
static robot_pose_t s_current_pose;
static int32_t s_gripper_position;
static uint8_t s_gripper_phase;
static bool s_calibrated;

static const uint8_t GRIPPER_HALF_STEP_SEQUENCE[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1},
};

static void a4988_enable(bool enabled)
{
    gpio_set_level(ROBOT_A4988_ENABLE_GPIO, enabled ? 0 : 1);
}

void robot_a4988_hold(void)
{
    a4988_enable(true);
}

void robot_a4988_release(void)
{
    a4988_enable(false);
}

static void gripper_apply_phase(uint8_t phase)
{
    const uint8_t *level = GRIPPER_HALF_STEP_SEQUENCE[phase & 0x07U];
    gpio_set_level(ROBOT_ULN_IN1_GPIO, level[0]);
    gpio_set_level(ROBOT_ULN_IN2_GPIO, level[1]);
    gpio_set_level(ROBOT_ULN_IN3_GPIO, level[2]);
    gpio_set_level(ROBOT_ULN_IN4_GPIO, level[3]);
}

void robot_gripper_release_coils(void)
{
    gpio_set_level(ROBOT_ULN_IN1_GPIO, 0);
    gpio_set_level(ROBOT_ULN_IN2_GPIO, 0);
    gpio_set_level(ROBOT_ULN_IN3_GPIO, 0);
    gpio_set_level(ROBOT_ULN_IN4_GPIO, 0);
}

static bool stop_now(volatile bool *stop_requested)
{
    return stop_requested != NULL && *stop_requested;
}

static uint32_t profile_half_period(const robot_motion_profile_t *profile,
                                    uint32_t index,
                                    uint32_t total)
{
    uint32_t ramp = profile->ramp_master_steps;
    if (ramp * 2U > total) {
        ramp = total / 2U;
    }
    if (ramp == 0U || profile->start_half_period_us <= profile->cruise_half_period_us) {
        return profile->cruise_half_period_us;
    }

    const uint32_t difference = profile->start_half_period_us - profile->cruise_half_period_us;
    if (index < ramp) {
        return profile->start_half_period_us - (difference * index / ramp);
    }

    const uint32_t remaining = total - index - 1U;
    if (remaining < ramp) {
        return profile->start_half_period_us - (difference * remaining / ramp);
    }

    return profile->cruise_half_period_us;
}

static void set_axis_direction(gpio_num_t dir_gpio, bool positive, bool invert)
{
    const bool level = positive ^ invert;
    gpio_set_level(dir_gpio, level ? 1 : 0);
}

static uint32_t ceil_div_u32(uint32_t value, uint32_t divisor)
{
    return (value + divisor - 1U) / divisor;
}

static int32_t interpolate_axis(int32_t start, int32_t delta,
                                uint32_t index, uint32_t total)
{
    return start + (int32_t)(((int64_t)delta * (int64_t)index) / (int64_t)total);
}

bool robot_pose_is_within_limits(robot_pose_t pose)
{
    return pose.x >= ROBOT_X_MIN_STEPS && pose.x <= ROBOT_X_MAX_STEPS &&
           pose.y >= ROBOT_Y_MIN_STEPS && pose.y <= ROBOT_Y_MAX_STEPS &&
           pose.z >= ROBOT_Z_MIN_STEPS && pose.z <= ROBOT_Z_MAX_STEPS;
}

esp_err_t robot_motion_init(void)
{
    const uint64_t output_mask =
        (1ULL << ROBOT_X_STEP_GPIO) |
        (1ULL << ROBOT_X_DIR_GPIO) |
        (1ULL << ROBOT_Y_STEP_GPIO) |
        (1ULL << ROBOT_Y_DIR_GPIO) |
        (1ULL << ROBOT_Z_STEP_GPIO) |
        (1ULL << ROBOT_Z_DIR_GPIO) |
        (1ULL << ROBOT_A4988_ENABLE_GPIO) |
        (1ULL << ROBOT_ULN_IN1_GPIO) |
        (1ULL << ROBOT_ULN_IN2_GPIO) |
        (1ULL << ROBOT_ULN_IN3_GPIO) |
        (1ULL << ROBOT_ULN_IN4_GPIO);

    const gpio_config_t output_config = {
        .pin_bit_mask = output_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&output_config);
    if (err != ESP_OK) {
        return err;
    }

    gpio_set_level(ROBOT_X_STEP_GPIO, 0);
    gpio_set_level(ROBOT_Y_STEP_GPIO, 0);
    gpio_set_level(ROBOT_Z_STEP_GPIO, 0);
    gpio_set_level(ROBOT_X_DIR_GPIO, 0);
    gpio_set_level(ROBOT_Y_DIR_GPIO, 0);
    gpio_set_level(ROBOT_Z_DIR_GPIO, 0);
    robot_a4988_release();
    robot_gripper_release_coils();

    s_motion_mutex = xSemaphoreCreateMutex();
    if (s_motion_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    s_current_pose = (robot_pose_t){0, 0, 0};
    s_gripper_position = 0;
    s_gripper_phase = 0;
    s_calibrated = false;
    return ESP_OK;
}

void robot_set_calibrated_zero(void)
{
    s_current_pose = (robot_pose_t){0, 0, 0};
    s_gripper_position = 0;
    s_calibrated = true;
}

bool robot_is_calibrated(void)
{
    return s_calibrated;
}

robot_pose_t robot_get_current_pose(void)
{
    return s_current_pose;
}

int32_t robot_get_gripper_position(void)
{
    return s_gripper_position;
}

static esp_err_t move_segment_locked(robot_pose_t target,
                                     const robot_motion_profile_t *profile,
                                     volatile bool *stop_requested)
{
    const int32_t dx = target.x - s_current_pose.x;
    const int32_t dy = target.y - s_current_pose.y;
    const int32_t dz = target.z - s_current_pose.z;
    const uint32_t ax = (uint32_t)labs(dx);
    const uint32_t ay = (uint32_t)labs(dy);
    const uint32_t az = (uint32_t)labs(dz);
    uint32_t master = ax;
    if (ay > master) master = ay;
    if (az > master) master = az;

    if (master == 0U) {
        return ESP_OK;
    }

    set_axis_direction(ROBOT_X_DIR_GPIO, dx >= 0, ROBOT_X_DIR_INVERT != 0);
    set_axis_direction(ROBOT_Y_DIR_GPIO, dy >= 0, ROBOT_Y_DIR_INVERT != 0);
    set_axis_direction(ROBOT_Z_DIR_GPIO, dz >= 0, ROBOT_Z_DIR_INVERT != 0);
    esp_rom_delay_us(ROBOT_DIR_SETUP_US);
    a4988_enable(true);
    vTaskDelay(pdMS_TO_TICKS(30));

    uint32_t ex = 0U;
    uint32_t ey = 0U;
    uint32_t ez = 0U;
    esp_err_t result = ESP_OK;

    for (uint32_t i = 0; i < master; ++i) {
        if (stop_now(stop_requested)) {
            result = ESP_ERR_INVALID_STATE;
            break;
        }

        ex += ax;
        ey += ay;
        ez += az;

        bool pulse_x = false;
        bool pulse_y = false;
        bool pulse_z = false;

        if (ex >= master) {
            ex -= master;
            pulse_x = true;
            gpio_set_level(ROBOT_X_STEP_GPIO, 1);
        }
        if (ey >= master) {
            ey -= master;
            pulse_y = true;
            gpio_set_level(ROBOT_Y_STEP_GPIO, 1);
        }
        if (ez >= master) {
            ez -= master;
            pulse_z = true;
            gpio_set_level(ROBOT_Z_STEP_GPIO, 1);
        }

        const uint32_t half_period_us = profile_half_period(profile, i, master);
        esp_rom_delay_us(half_period_us);

        if (pulse_x) {
            gpio_set_level(ROBOT_X_STEP_GPIO, 0);
            s_current_pose.x += (dx >= 0) ? 1 : -1;
        }
        if (pulse_y) {
            gpio_set_level(ROBOT_Y_STEP_GPIO, 0);
            s_current_pose.y += (dy >= 0) ? 1 : -1;
        }
        if (pulse_z) {
            gpio_set_level(ROBOT_Z_STEP_GPIO, 0);
            s_current_pose.z += (dz >= 0) ? 1 : -1;
        }

        esp_rom_delay_us(half_period_us);
    }

    return result;
}

esp_err_t robot_move_to(robot_pose_t target,
                        const robot_motion_profile_t *profile,
                        volatile bool *stop_requested)
{
    if (!s_calibrated || profile == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!robot_pose_is_within_limits(target)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_motion_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    const robot_pose_t start = s_current_pose;
    const int32_t dx = target.x - start.x;
    const int32_t dy = target.y - start.y;
    const int32_t dz = target.z - start.z;
    const uint32_t ay = (uint32_t)labs(dy);
    const uint32_t az = (uint32_t)labs(dz);
    uint32_t segments = ceil_div_u32(ay, ROBOT_YZ_MAX_SEGMENT_STEPS);
    const uint32_t z_segments = ceil_div_u32(az, ROBOT_YZ_MAX_SEGMENT_STEPS);
    if (z_segments > segments) {
        segments = z_segments;
    }
    if (segments == 0U) {
        segments = 1U;
    }

    esp_err_t result = ESP_OK;
    for (uint32_t i = 1U; i <= segments; ++i) {
        const robot_pose_t waypoint = {
            .x = interpolate_axis(start.x, dx, i, segments),
            .y = interpolate_axis(start.y, dy, i, segments),
            .z = interpolate_axis(start.z, dz, i, segments),
        };

        result = move_segment_locked(waypoint, profile, stop_requested);
        if (result != ESP_OK) {
            break;
        }
    }

    xSemaphoreGive(s_motion_mutex);
    return result;
}

esp_err_t robot_jog_axis(char axis, int32_t steps, volatile bool *stop_requested)
{
    robot_pose_t target = s_current_pose;
    switch (axis) {
        case 'x': case 'X': target.x += steps; break;
        case 'y': case 'Y': target.y += steps; break;
        case 'z': case 'Z': target.z += steps; break;
        default: return ESP_ERR_INVALID_ARG;
    }

    const robot_motion_profile_t profile = {
        .start_half_period_us = ROBOT_JOG_START_HALF_US,
        .cruise_half_period_us = ROBOT_JOG_CRUISE_HALF_US,
        .ramp_master_steps = ROBOT_JOG_RAMP_STEPS,
    };
    return robot_move_to(target, &profile, stop_requested);
}

esp_err_t robot_gripper_move_to(int32_t target_steps, volatile bool *stop_requested)
{
    if (!s_calibrated) {
        return ESP_ERR_INVALID_STATE;
    }
    if (target_steps < ROBOT_GRIPPER_OPEN_POSITION ||
        target_steps > ROBOT_GRIPPER_MAX_POSITION) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_motion_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    const int32_t delta = target_steps - s_gripper_position;
    const int direction = (delta >= 0 ? 1 : -1) * ROBOT_GRIPPER_CLOSE_DIR;
    const uint32_t steps = (uint32_t)labs(delta);
    esp_err_t result = ESP_OK;

    for (uint32_t i = 0; i < steps; ++i) {
        if (stop_now(stop_requested)) {
            result = ESP_ERR_INVALID_STATE;
            break;
        }
        if (direction > 0) {
            s_gripper_phase = (uint8_t)((s_gripper_phase + 1U) & 0x07U);
        } else {
            s_gripper_phase = (uint8_t)((s_gripper_phase + 7U) & 0x07U);
        }
        gripper_apply_phase(s_gripper_phase);
        esp_rom_delay_us(ROBOT_GRIPPER_STEP_DELAY_US);
        s_gripper_position += (delta >= 0) ? 1 : -1;
    }

    xSemaphoreGive(s_motion_mutex);
    return result;
}

esp_err_t robot_gripper_jog(int32_t delta_steps, volatile bool *stop_requested)
{
    return robot_gripper_move_to(s_gripper_position + delta_steps, stop_requested);
}

esp_err_t robot_gripper_raw_step(int32_t signed_steps, volatile bool *stop_requested)
{
    if (signed_steps == 0) {
        return ESP_OK;
    }
    if (xSemaphoreTake(s_motion_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    const int direction = (signed_steps > 0 ? 1 : -1) * ROBOT_GRIPPER_CLOSE_DIR;
    const uint32_t steps = (uint32_t)labs(signed_steps);
    esp_err_t result = ESP_OK;

    for (uint32_t i = 0; i < steps; ++i) {
        if (stop_now(stop_requested)) {
            result = ESP_ERR_INVALID_STATE;
            break;
        }
        if (direction > 0) {
            s_gripper_phase = (uint8_t)((s_gripper_phase + 1U) & 0x07U);
        } else {
            s_gripper_phase = (uint8_t)((s_gripper_phase + 7U) & 0x07U);
        }
        gripper_apply_phase(s_gripper_phase);
        esp_rom_delay_us(ROBOT_GRIPPER_STEP_DELAY_US);
    }

    xSemaphoreGive(s_motion_mutex);
    return result;
}
