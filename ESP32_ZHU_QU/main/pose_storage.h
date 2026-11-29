#pragma once

#include "esp_err.h"
#include "robot_types.h"

esp_err_t pose_storage_init(void);
esp_err_t pose_storage_load(robot_pose_t poses[POSE_COUNT]);
esp_err_t pose_storage_save(const robot_pose_t poses[POSE_COUNT]);
esp_err_t pose_storage_erase(void);
