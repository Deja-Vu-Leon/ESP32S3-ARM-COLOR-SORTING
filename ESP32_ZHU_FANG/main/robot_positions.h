#pragma once

#include "robot_types.h"

extern const robot_pose_t g_default_poses[POSE_COUNT];
extern const char *const g_pose_names[POSE_COUNT];

int robot_pose_id_from_name(const char *name);
