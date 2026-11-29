#include "robot_positions.h"

#include <string.h>

/* Teach every point with: jog ...; teach <name>; then save. */
const robot_pose_t g_default_poses[POSE_COUNT] = {
    [POSE_HOME] = {0, -90, 100}, [POSE_BACK] = {0, 0, 0}, [POSE_SAFE] = {130, -90, 100},
    [POSE_CONVEYOR_ABOVE] = {220, 50, 71}, [POSE_CONVEYOR_PLACE] = {220, 50, 41},

    /* Safe placeholders only. Teach all 12 physical slots before automatic use. */
    [POSE_RED1_ABOVE] = {155, -40, 100}, [POSE_RED1_PICK] = {150, -10, 38},
    [POSE_RED2_ABOVE] = {110, 35, 130}, [POSE_RED2_PICK] = {110, 45, 90},
    [POSE_RED3_ABOVE] = {110, -90, 40}, [POSE_RED3_PICK] = {110, -60, 0},
    [POSE_GREEN1_ABOVE] = {70, -20, 70}, [POSE_GREEN1_PICK] = {70, -15, 35},
    [POSE_GREEN2_ABOVE] = {20, -30, 80}, [POSE_GREEN2_PICK] = {20, -10, 50},
    [POSE_GREEN3_ABOVE] = {-40, -80, 30}, [POSE_GREEN3_PICK] = {-40, -55, -10},
    [POSE_BLUE1_ABOVE] = {25, -100, 40}, [POSE_BLUE1_PICK] = {25, -60, -10},
    [POSE_BLUE2_ABOVE] = {-25, -20, 70}, [POSE_BLUE2_PICK] = {-25, 0, 40},
    [POSE_BLUE3_ABOVE] = {0, 0, 0}, [POSE_BLUE3_PICK] = {0, 0, 0},
    [POSE_GRAY1_ABOVE] = {0, 0, 0}, [POSE_GRAY1_PICK] = {0, 0, 0},
    [POSE_GRAY2_ABOVE] = {0, 0, 0}, [POSE_GRAY2_PICK] = {0, 0, 0},
    [POSE_GRAY3_ABOVE] = {0, 0, 0}, [POSE_GRAY3_PICK] = {0, 0, 0},
};

const char *const g_pose_names[POSE_COUNT] = {
    [POSE_HOME]="home", [POSE_BACK]="back", [POSE_SAFE]="safe",
    [POSE_CONVEYOR_ABOVE]="conveyor_above", [POSE_CONVEYOR_PLACE]="conveyor_place",
    [POSE_RED1_ABOVE]="red1_above", [POSE_RED1_PICK]="red1_pick",
    [POSE_RED2_ABOVE]="red2_above", [POSE_RED2_PICK]="red2_pick",
    [POSE_RED3_ABOVE]="red3_above", [POSE_RED3_PICK]="red3_pick",
    [POSE_GREEN1_ABOVE]="green1_above", [POSE_GREEN1_PICK]="green1_pick",
    [POSE_GREEN2_ABOVE]="green2_above", [POSE_GREEN2_PICK]="green2_pick",
    [POSE_GREEN3_ABOVE]="green3_above", [POSE_GREEN3_PICK]="green3_pick",
    [POSE_BLUE1_ABOVE]="blue1_above", [POSE_BLUE1_PICK]="blue1_pick",
    [POSE_BLUE2_ABOVE]="blue2_above", [POSE_BLUE2_PICK]="blue2_pick",
    [POSE_BLUE3_ABOVE]="blue3_above", [POSE_BLUE3_PICK]="blue3_pick",
    [POSE_GRAY1_ABOVE]="gray1_above", [POSE_GRAY1_PICK]="gray1_pick",
    [POSE_GRAY2_ABOVE]="gray2_above", [POSE_GRAY2_PICK]="gray2_pick",
    [POSE_GRAY3_ABOVE]="gray3_above", [POSE_GRAY3_PICK]="gray3_pick",
};

int robot_pose_id_from_name(const char *name)
{
    if (name == NULL) return -1;
    for (int i = 0; i < POSE_COUNT; ++i)
        if (strcmp(name, g_pose_names[i]) == 0) return i;
    return -1;
}
