#pragma once

#include "driver/gpio.h"

/* ========================================================================== */
/* 1. 硬件引脚：沿用你此前确认的 ESP32-S3 UNO + A4988 扩展板接线             */
/* ========================================================================== */
#define ROBOT_X_STEP_GPIO          GPIO_NUM_18
#define ROBOT_X_DIR_GPIO           GPIO_NUM_20
#define ROBOT_Y_STEP_GPIO          GPIO_NUM_17
#define ROBOT_Y_DIR_GPIO           GPIO_NUM_3
#define ROBOT_Z_STEP_GPIO          GPIO_NUM_19
#define ROBOT_Z_DIR_GPIO           GPIO_NUM_14
#define ROBOT_A4988_ENABLE_GPIO    GPIO_NUM_21   /* A4988 EN：低电平使能 */

#define ROBOT_ULN_IN1_GPIO         GPIO_NUM_4
#define ROBOT_ULN_IN2_GPIO         GPIO_NUM_5
#define ROBOT_ULN_IN3_GPIO         GPIO_NUM_6
#define ROBOT_ULN_IN4_GPIO         GPIO_NUM_7

/*
 * 如果某轴正负方向与命令相反，将对应宏由 0 改成 1。
 * 修改后不需要改所有坐标，只需重新编译烧录并重新校准。
 */
#define ROBOT_X_DIR_INVERT         0
#define ROBOT_Y_DIR_INVERT         0
#define ROBOT_Z_DIR_INVERT         0

/* 夹爪正方向定义：1 表示正方向用于闭合；方向相反时改成 -1。 */
#define ROBOT_GRIPPER_CLOSE_DIR    1

/* ========================================================================== */
/* 2. 运动速度：已采用保守低速和梯形加减速，优先保证 Y/Z 抬升稳定             */
/* ========================================================================== */
#define ROBOT_DIR_SETUP_US                 20U
#define ROBOT_NORMAL_START_HALF_US         14000U
#define ROBOT_NORMAL_CRUISE_HALF_US        8000U
#define ROBOT_NORMAL_RAMP_STEPS            120U

#define ROBOT_LIFT_START_HALF_US           18000U
#define ROBOT_LIFT_CRUISE_HALF_US          8500U
#define ROBOT_LIFT_RAMP_STEPS              160U

#define ROBOT_JOG_START_HALF_US             16000U
#define ROBOT_JOG_CRUISE_HALF_US             9000U
#define ROBOT_JOG_RAMP_STEPS                  80U

/*
 * Y/Z axes are more prone to slipping under load.  Long logical moves are
 * split into waypoints so each Y/Z segment is at most this many STEP pulses.
 */
#define ROBOT_YZ_MAX_SEGMENT_STEPS            10U

/* 28BYJ-48 使用八拍半步序列。数值越大，夹爪越慢。 */
#define ROBOT_GRIPPER_STEP_DELAY_US          6000U
#define ROBOT_GRIPPER_OPEN_POSITION             0
#define ROBOT_GRIPPER_CLOSE_POSITION          700
#define ROBOT_GRIPPER_MAX_POSITION            950
#define ROBOT_GRIPPER_SETTLE_MS                500U

/* 动作间停顿。 */
#define ROBOT_BEFORE_GRIPPER_ACTION_MS        3000U
#define ROBOT_AFTER_GRAB_MS                    700U
#define ROBOT_AFTER_RELEASE_MS                 500U
#define ROBOT_BETWEEN_OBJECTS_MS               400U
/* Receive RECOVER only after the final position placement has settled. */
#define ROBOT_BEFORE_COLOR_SORT_MS            7000U

/* ESP-NOW 主从机必须使用相同信道。闭合时收到从机 ACK 后再等待 4 秒。 */
#define ROBOT_ESPNOW_CHANNEL                      1U
#define ROBOT_ESPNOW_ACK_TIMEOUT_MS            2000U
#define ROBOT_ESPNOW_SEND_RETRIES                  3U
#define ROBOT_ESPNOW_RESPONSE_TIME_MS           3000U

/* ========================================================================== */
/* 3. 软件限位：单位均为 A4988 的 STEP 脉冲数                                 */
/* ========================================================================== */
#define ROBOT_X_MIN_STEPS                    (-8000)
#define ROBOT_X_MAX_STEPS                      8000
#define ROBOT_Y_MIN_STEPS                    (-8000)
#define ROBOT_Y_MAX_STEPS                      8000
#define ROBOT_Z_MIN_STEPS                    (-8000)
#define ROBOT_Z_MAX_STEPS                      8000

/*
 * 任务完成后保持 A4988 使能，防止 Y/Z 轴在重力作用下掉落。
 * 因为三个 A4988 共用 EN，三个电机都会保持通电。必须正确设置 VREF 并监测温度。
 */
#define ROBOT_HOLD_AFTER_TASK                    1

/*
 * 为防止尚未调好的占位坐标造成碰撞，默认不在 cal 后立即自动运行。
 * 完成全部点位示教并 save 后，可改为 1；也可直接在串口输入：cal run
 */
#define ROBOT_AUTO_RUN_AFTER_CALIBRATION          0

#define ROBOT_TASK_STACK_SIZE                  6144
#define ROBOT_TASK_PRIORITY                       5
