#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "robot_types.h"

esp_err_t robot_motion_init(void);

void robot_set_calibrated_zero(void);
bool robot_is_calibrated(void);

robot_pose_t robot_get_current_pose(void);
int32_t robot_get_gripper_position(void);

bool robot_pose_is_within_limits(robot_pose_t pose);
esp_err_t robot_move_to(robot_pose_t target,
                        const robot_motion_profile_t *profile,
                        volatile bool *stop_requested);
esp_err_t robot_jog_axis(char axis, int32_t steps, volatile bool *stop_requested);

esp_err_t robot_gripper_move_to(int32_t target_steps, volatile bool *stop_requested);
esp_err_t robot_gripper_jog(int32_t delta_steps, volatile bool *stop_requested);
esp_err_t robot_gripper_raw_step(int32_t signed_steps, volatile bool *stop_requested);
void robot_gripper_release_coils(void);

void robot_a4988_hold(void);
void robot_a4988_release(void);
