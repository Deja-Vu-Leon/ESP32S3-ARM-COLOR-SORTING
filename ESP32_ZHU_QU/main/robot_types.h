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
    POSE_CONVEYOR_PLACE,

    /* Keep these 24 source poses contiguous: color * 3 slots * 2 poses. */
    POSE_RED1_ABOVE, POSE_RED1_PICK,
    POSE_RED2_ABOVE, POSE_RED2_PICK,
    POSE_RED3_ABOVE, POSE_RED3_PICK,
    POSE_GREEN1_ABOVE, POSE_GREEN1_PICK,
    POSE_GREEN2_ABOVE, POSE_GREEN2_PICK,
    POSE_GREEN3_ABOVE, POSE_GREEN3_PICK,
    POSE_BLUE1_ABOVE, POSE_BLUE1_PICK,
    POSE_BLUE2_ABOVE, POSE_BLUE2_PICK,
    POSE_BLUE3_ABOVE, POSE_BLUE3_PICK,
    POSE_GRAY1_ABOVE, POSE_GRAY1_PICK,
    POSE_GRAY2_ABOVE, POSE_GRAY2_PICK,
    POSE_GRAY3_ABOVE, POSE_GRAY3_PICK,

    POSE_COUNT
} robot_pose_id_t;

typedef struct {
    uint32_t start_half_period_us;
    uint32_t cruise_half_period_us;
    uint32_t ramp_master_steps;
} robot_motion_profile_t;
