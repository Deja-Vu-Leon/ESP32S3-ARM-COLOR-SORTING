#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
} robot_pose_t;

typedef enum {
    POSE_HOME = 0,
    POSE_BACK,
    POSE_SAFE,

    POSE_CONVEYOR_ABOVE,
    POSE_CONVEYOR_PICK,
    POSE_POSITION1_ABOVE, POSE_POSITION1_PLACE,
    POSE_POSITION2_ABOVE, POSE_POSITION2_PLACE,
    POSE_POSITION3_ABOVE, POSE_POSITION3_PLACE,
    POSE_POSITION4_ABOVE, POSE_POSITION4_PLACE,
    POSE_RED_BIN_ABOVE, POSE_RED_BIN_PLACE,
    POSE_GREEN_BIN_ABOVE, POSE_GREEN_BIN_PLACE,
    POSE_BLUE_BIN_ABOVE, POSE_BLUE_BIN_PLACE,
    POSE_GRAY_BIN_ABOVE, POSE_GRAY_BIN_PLACE,

    POSE_COUNT
} robot_pose_id_t;

typedef struct {
    uint32_t start_half_period_us;
    uint32_t cruise_half_period_us;
    uint32_t ramp_master_steps;
} robot_motion_profile_t;
