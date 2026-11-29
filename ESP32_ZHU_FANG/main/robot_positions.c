#include "robot_positions.h"

#include <string.h>

/* Teach every point with: jog ...; teach <name>; then save. */
const robot_pose_t g_default_poses[POSE_COUNT] = {
    [POSE_HOME] = {0, -90, 100}, [POSE_BACK] = {0, 0, 0}, [POSE_SAFE] = {130, -90, 100},
    [POSE_CONVEYOR_ABOVE] = {220, 50, 71}, [POSE_CONVEYOR_PICK] = {220, 50, 41},
    [POSE_POSITION1_ABOVE] = {155, -40, 100}, [POSE_POSITION1_PLACE] = {150, -10, 38},
    [POSE_POSITION2_ABOVE] = {110, 35, 130}, [POSE_POSITION2_PLACE] = {110, 45, 90},
    [POSE_POSITION3_ABOVE] = {110, -90, 40}, [POSE_POSITION3_PLACE] = {110, -60, 0},
    [POSE_POSITION4_ABOVE] = {70, -20, 70}, [POSE_POSITION4_PLACE] = {70, -15, 35},
    [POSE_RED_BIN_ABOVE] = {20, -30, 80}, [POSE_RED_BIN_PLACE] = {20, -10, 50},
    [POSE_GREEN_BIN_ABOVE] = {-40, -80, 30}, [POSE_GREEN_BIN_PLACE] = {-40, -55, -10},
    [POSE_BLUE_BIN_ABOVE] = {25, -100, 40}, [POSE_BLUE_BIN_PLACE] = {25, -60, -10},
    [POSE_GRAY_BIN_ABOVE] = {-25, -20, 70}, [POSE_GRAY_BIN_PLACE] = {-25, 0, 40},
};

const char *const g_pose_names[POSE_COUNT] = {
    [POSE_HOME]="home", [POSE_BACK]="back", [POSE_SAFE]="safe",
    [POSE_CONVEYOR_ABOVE]="conveyor_above", [POSE_CONVEYOR_PICK]="conveyor_pick",
    [POSE_POSITION1_ABOVE]="pos1_above", [POSE_POSITION1_PLACE]="pos1_place",
    [POSE_POSITION2_ABOVE]="pos2_above", [POSE_POSITION2_PLACE]="pos2_place",
    [POSE_POSITION3_ABOVE]="pos3_above", [POSE_POSITION3_PLACE]="pos3_place",
    [POSE_POSITION4_ABOVE]="pos4_above", [POSE_POSITION4_PLACE]="pos4_place",
    [POSE_RED_BIN_ABOVE]="red_bin_above", [POSE_RED_BIN_PLACE]="red_bin_place",
    [POSE_GREEN_BIN_ABOVE]="green_bin_above", [POSE_GREEN_BIN_PLACE]="green_bin_place",
    [POSE_BLUE_BIN_ABOVE]="blue_bin_above", [POSE_BLUE_BIN_PLACE]="blue_bin_place",
    [POSE_GRAY_BIN_ABOVE]="gray_bin_above", [POSE_GRAY_BIN_PLACE]="gray_bin_place",
};

int robot_pose_id_from_name(const char *name)
{
    if (name == NULL) return -1;
    for (int i = 0; i < POSE_COUNT; ++i)
        if (strcmp(name, g_pose_names[i]) == 0) return i;
    return -1;
}
