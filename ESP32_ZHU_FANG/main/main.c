#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_console.h"
#include "esp_err.h"
#include "esp_log.h"
#include "ble_console.h"
#include "espnow_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "pose_storage.h"
#include "robot_config.h"
#include "robot_motion.h"
#include "robot_positions.h"

static const char *TAG = "PICK_PLACE";

static robot_pose_t s_poses[POSE_COUNT];
static TaskHandle_t s_task_handle;
static volatile bool s_task_running;
static volatile bool s_stop_requested;
static volatile bool s_waiting_for_slave_cal;
typedef struct { uint8_t type; uint32_t sequence; uint8_t position, color; } workflow_event_t;
static QueueHandle_t s_workflow_queue;
static uint8_t s_position_colors[4];
#define COLOR_EMPTY 0xffU

typedef struct {
    bool valid;
    workflow_event_t event;
} completed_workflow_t;

#define COMPLETED_WORKFLOW_CACHE_SIZE 8U
static completed_workflow_t s_completed_workflows[COMPLETED_WORKFLOW_CACHE_SIZE];
static size_t s_next_completed_workflow;
static volatile bool s_have_completed_cal;
static volatile uint32_t s_completed_cal_sequence;

static int cmd_status(int argc, char **argv);

static const robot_motion_profile_t PROFILE_NORMAL = {
    .start_half_period_us = ROBOT_NORMAL_START_HALF_US,
    .cruise_half_period_us = ROBOT_NORMAL_CRUISE_HALF_US,
    .ramp_master_steps = ROBOT_NORMAL_RAMP_STEPS,
};

static const robot_motion_profile_t PROFILE_LIFT = {
    .start_half_period_us = ROBOT_LIFT_START_HALF_US,
    .cruise_half_period_us = ROBOT_LIFT_CRUISE_HALF_US,
    .ramp_master_steps = ROBOT_LIFT_RAMP_STEPS,
};

static void print_pose(robot_pose_t pose)
{
    printf("X=%ld, Y=%ld, Z=%ld",
           (long)pose.x, (long)pose.y, (long)pose.z);
}

static void print_startup_instructions(void)
{
    printf("\n============================================================\n");
    printf(" ESP32-S3 三轴机械臂：三物块 -> 三盒子固定点位搬运\n");
    printf("============================================================\n");
    printf("本项目没有原点限位开关，因此每次上电必须执行一次人工零点校准。\n\n");
    printf("校准步骤：\n");
    printf("  1. 清空机械臂运动范围，确认急停/断电方式可用；\n");
    printf("  2. 断开 A4988 保持力后，把机械臂放到安全 HOME 姿态；\n");
    printf("  3. 用 graw 正/负半步慢慢把夹爪调整到完全张开状态；\n");
    printf("  4. 输入 cal，将当前位置设为 X=0,Y=0,Z=0，夹爪=0；\n");
    printf("  5. 点位未示教前不要直接 run。先用 jog/teach/save 调整。\n\n");
    printf("常用命令：help、graw -100、cal、cal run、jog x 100、gstep 50、teach safe、poses、save、run、stop\n");
    printf("GPIO19/20 用作电机信号时，请优先通过开发板 USB-UART 接口监视串口。\n\n");
}

static bool parse_i32(const char *text, int32_t *value)
{
    if (text == NULL || value == NULL || *text == '\0') {
        return false;
    }
    char *end = NULL;
    const long parsed = strtol(text, &end, 10);
    if (end == text || *end != '\0' || parsed < INT32_MIN || parsed > INT32_MAX) {
        return false;
    }
    *value = (int32_t)parsed;
    return true;
}

static esp_err_t move_named(robot_pose_id_t id,
                            const robot_motion_profile_t *profile)
{
    if (s_stop_requested) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "移动到 %-12s : X=%ld Y=%ld Z=%ld",
             g_pose_names[id],
             (long)s_poses[id].x,
             (long)s_poses[id].y,
             (long)s_poses[id].z);
    return robot_move_to(s_poses[id], profile, &s_stop_requested);
}

static esp_err_t close_grippers_synchronously(void)
{
    esp_err_t err = espnow_master_close_and_wait(ROBOT_ESPNOW_RESPONSE_TIME_MS,
                                                  &s_stop_requested);
    if (err != ESP_OK) {
        return err;
    }
    return robot_gripper_move_to(ROBOT_GRIPPER_CLOSE_POSITION, &s_stop_requested);
}

static esp_err_t open_grippers_synchronously(void)
{
    esp_err_t err = espnow_master_open(&s_stop_requested);
    if (err != ESP_OK) {
        return err;
    }
    return robot_gripper_move_to(ROBOT_GRIPPER_OPEN_POSITION, &s_stop_requested);
}

static esp_err_t pick_and_place(robot_pose_id_t object_above,
                                robot_pose_id_t object_pick,
                                robot_pose_id_t box_above,
                                robot_pose_id_t box_place,
                                int index)
{
    ESP_LOGI(TAG, "========== 开始搬运物块 %d =========", index);

    esp_err_t err = move_named(POSE_SAFE, &PROFILE_NORMAL);
    if (err != ESP_OK) return err;

    err = move_named(object_above, &PROFILE_NORMAL);
    if (err != ESP_OK) return err;

    err = move_named(object_pick, &PROFILE_LIFT);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(ROBOT_BEFORE_GRIPPER_ACTION_MS));

    ESP_LOGI(TAG, "闭合夹爪");
    err = close_grippers_synchronously();
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(ROBOT_AFTER_GRAB_MS));

    /* 从物块位置抬起：使用更慢的 LIFT 曲线，减轻重力负载下的失步。 */
    err = move_named(object_above, &PROFILE_LIFT);
    if (err != ESP_OK) return err;

    err = move_named(POSE_SAFE, &PROFILE_LIFT);
    if (err != ESP_OK) return err;

    err = move_named(box_above, &PROFILE_NORMAL);
    if (err != ESP_OK) return err;

    err = move_named(box_place, &PROFILE_LIFT);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(ROBOT_BEFORE_GRIPPER_ACTION_MS));

    ESP_LOGI(TAG, "张开夹爪，释放物块 %d", index);
    err = open_grippers_synchronously();
    if (err != ESP_OK) return err;
    robot_gripper_release_coils();
    vTaskDelay(pdMS_TO_TICKS(ROBOT_AFTER_RELEASE_MS));

    err = move_named(box_above, &PROFILE_LIFT);
    if (err != ESP_OK) return err;

    err = move_named(POSE_SAFE, &PROFILE_NORMAL);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "========== 物块 %d 搬运完成 =========", index);
    vTaskDelay(pdMS_TO_TICKS(ROBOT_BETWEEN_OBJECTS_MS));
    return ESP_OK;
}

static bool workflow_was_completed(const workflow_event_t *event)
{
    for (size_t i = 0; i < COMPLETED_WORKFLOW_CACHE_SIZE; ++i) {
        if (!s_completed_workflows[i].valid) {
            continue;
        }
        const workflow_event_t *done = &s_completed_workflows[i].event;
        if (done->type == event->type && done->sequence == event->sequence &&
            done->position == event->position && done->color == event->color) {
            return true;
        }
    }
    return false;
}

static void workflow_mark_completed(const workflow_event_t *event)
{
    s_completed_workflows[s_next_completed_workflow].event = *event;
    s_completed_workflows[s_next_completed_workflow].valid = true;
    s_next_completed_workflow =
        (s_next_completed_workflow + 1U) % COMPLETED_WORKFLOW_CACHE_SIZE;
    if (event->type == ROBOT_ESPNOW_MSG_CAL) {
        s_completed_cal_sequence = event->sequence;
        s_have_completed_cal = true;
    }
}

static esp_err_t workflow_resend_completion(const workflow_event_t *event)
{
    switch (event->type) {
        case ROBOT_ESPNOW_MSG_CAL:
            return espnow_master_send_cal_done();
        case ROBOT_ESPNOW_MSG_PICK:
            return espnow_master_send_pick_done(event->position, event->color);
        case ROBOT_ESPNOW_MSG_RECOVER:
            return espnow_master_send_recover_done();
        default:
            return ESP_ERR_INVALID_ARG;
    }
}

static void workflow_event_received(uint8_t type, uint32_t sequence,
                                    uint8_t position, uint8_t color)
{
    workflow_event_t event = {
        .type = type,
        .sequence = sequence,
        .position = position,
        .color = color,
    };
    const bool completed_cal = s_have_completed_cal &&
                               s_completed_cal_sequence == sequence;
    if (type == ROBOT_ESPNOW_MSG_CAL && !completed_cal) {
        /* Finish any active move, then execute the same zeroing as terminal cal. */
        s_stop_requested = true;
    }
    if (s_workflow_queue != NULL && xQueueSend(s_workflow_queue, &event, 0) != pdTRUE) {
        ble_console_notify_log("ERROR: ESPNOW workflow queue full");
    }
}

static void workflow_task(void *argument)
{
    (void)argument;
    workflow_event_t event;
    while (xQueueReceive(s_workflow_queue, &event, portMAX_DELAY) == pdTRUE) {
        if (workflow_was_completed(&event)) {
            const esp_err_t resend_err = workflow_resend_completion(&event);
            if (resend_err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to resend duplicate workflow completion: %s",
                         esp_err_to_name(resend_err));
            } else {
                ESP_LOGI(TAG, "Duplicate workflow seq=%lu: action skipped, completion resent",
                         (unsigned long)event.sequence);
            }
            continue;
        }
        if (event.type == ROBOT_ESPNOW_MSG_CAL) {
            robot_set_calibrated_zero();
            s_waiting_for_slave_cal = false;
            robot_a4988_hold();
            workflow_mark_completed(&event);
            const esp_err_t err = espnow_master_send_cal_done();
            if (err == ESP_OK) {
                printf("\n[ESPNOW] CAL complete. Current pose is HOME; CAL_DONE(role=1) sent.\n");
                ble_console_notify_log("CAL complete: CAL_DONE(role=1) sent");
            } else {
                ESP_LOGE(TAG, "CAL complete but CAL_DONE send failed: %s",
                         esp_err_to_name(err));
                ble_console_notify_log("ERROR: CAL_DONE send failed");
            }
            continue;
        }
        if (s_waiting_for_slave_cal || !robot_is_calibrated() || s_task_running) {
            ble_console_notify_log("ERROR: workflow ignored (not calibrated or busy)");
            continue;
        }
        s_task_running = true; s_stop_requested = false; robot_a4988_hold();
        esp_err_t err = ESP_OK;
        if (event.type == ROBOT_ESPNOW_MSG_PICK) {
            if (event.position < 1 || event.position > 4 || event.color > 3) err = ESP_ERR_INVALID_ARG;
            else {
                robot_pose_id_t above = (robot_pose_id_t)(POSE_POSITION1_ABOVE + (event.position - 1) * 2);
                robot_pose_id_t place = (robot_pose_id_t)(POSE_POSITION1_PLACE + (event.position - 1) * 2);
                char message[64];
                snprintf(message, sizeof(message), "PICK: color=%u, conveyor -> pos%u", event.color, event.position);
                ble_console_notify_log(message);
                err = pick_and_place(POSE_CONVEYOR_ABOVE, POSE_CONVEYOR_PICK, above, place, event.position);
                if (err == ESP_OK) {
                    s_position_colors[event.position - 1] = event.color;
                    workflow_mark_completed(&event);
                    err = espnow_master_send_pick_done(event.position, event.color);
                }
            }
        } else if (event.type == ROBOT_ESPNOW_MSG_RECOVER) {
            ble_console_notify_log("RECOVER: waiting 7 seconds before color sorting");
            vTaskDelay(pdMS_TO_TICKS(ROBOT_BEFORE_COLOR_SORT_MS));
            ble_console_notify_log("RECOVER: sorting stored colors");
            for (uint8_t p = 0; p < 4 && err == ESP_OK; ++p) if (s_position_colors[p] != COLOR_EMPTY) {
                robot_pose_id_t src_a=(robot_pose_id_t)(POSE_POSITION1_ABOVE+p*2), src_p=(robot_pose_id_t)(POSE_POSITION1_PLACE+p*2);
                robot_pose_id_t dst_a=(robot_pose_id_t)(POSE_RED_BIN_ABOVE+s_position_colors[p]*2), dst_p=(robot_pose_id_t)(POSE_RED_BIN_PLACE+s_position_colors[p]*2);
                err=pick_and_place(src_a,src_p,dst_a,dst_p,p+1); if (err==ESP_OK) s_position_colors[p]=COLOR_EMPTY;
            }
        }
        if (err == ESP_OK) {
            err = move_named(POSE_HOME, &PROFILE_LIFT);
            if (err == ESP_OK && event.type == ROBOT_ESPNOW_MSG_RECOVER) {
                ble_console_notify_log("RECOVER complete: home -> back");
                err = move_named(POSE_BACK, &PROFILE_LIFT);
                if (err == ESP_OK) {
                    workflow_mark_completed(&event);
                    err = espnow_master_send_recover_done();
                }
            }
            if (err == ESP_OK) {
                ble_console_notify_log(event.type == ROBOT_ESPNOW_MSG_RECOVER ? "RECOVER_DONE sent" : "PICK_DONE sent");
            }
        }
        else ble_console_notify_log("ERROR: robot action failed; no completion sent");
        robot_gripper_release_coils(); robot_a4988_hold(); s_task_running = false;
    }
}

static void robot_task(void *argument)
{
    (void)argument;
    s_task_running = true;
    s_stop_requested = false;
    robot_a4988_hold();

    ESP_LOGI(TAG, "三物块搬运任务开始");
    esp_err_t err = open_grippers_synchronously();

    if (err == ESP_OK) {
        err = pick_and_place(POSE_CONVEYOR_ABOVE, POSE_CONVEYOR_PICK,
                             POSE_POSITION1_ABOVE, POSE_POSITION1_PLACE, 1);
    }
    if (err == ESP_OK) {
        err = pick_and_place(POSE_CONVEYOR_ABOVE, POSE_CONVEYOR_PICK,
                             POSE_POSITION2_ABOVE, POSE_POSITION2_PLACE, 2);
    }
    if (err == ESP_OK) {
        err = pick_and_place(POSE_CONVEYOR_ABOVE, POSE_CONVEYOR_PICK,
                             POSE_POSITION3_ABOVE, POSE_POSITION3_PLACE, 3);
    }
    if (err == ESP_OK) {
        err = move_named(POSE_HOME, &PROFILE_LIFT);
    }

    if (s_stop_requested) {
        ESP_LOGW(TAG, "任务已停止。A4988 保持使能，防止机械臂突然下落；需要释放时输入 release。");
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "任务异常结束：%s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "全部三个物块已分别放入三个盒子。");
    }

    robot_gripper_release_coils();
#if ROBOT_HOLD_AFTER_TASK
    robot_a4988_hold();
    ESP_LOGW(TAG, "任务结束后保持 A4988 使能。请监测驱动器和电机温度，释放输入 release。");
#else
    robot_a4988_release();
#endif

    s_task_running = false;
    s_task_handle = NULL;
    vTaskDelete(NULL);
}

static esp_err_t start_robot_task(void)
{
    if (!robot_is_calibrated()) {
        printf("尚未校准。先把机械臂放到 HOME 且夹爪完全张开，然后输入 cal。\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_task_running) {
        printf("任务已经在运行。\n");
        return ESP_ERR_INVALID_STATE;
    }

    s_stop_requested = false;
    BaseType_t created = xTaskCreate(robot_task, "robot_task",
                                     ROBOT_TASK_STACK_SIZE, NULL,
                                     ROBOT_TASK_PRIORITY, &s_task_handle);
    if (created != pdPASS) {
        s_task_handle = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

static int cmd_cal(int argc, char **argv)
{
    if (s_task_running) {
        printf("任务运行中不能校准。先输入 stop。\n");
        return 1;
    }

    robot_set_calibrated_zero();
    s_waiting_for_slave_cal = false;
    robot_a4988_hold();
    printf("校准完成：当前位置已设为 HOME = X0 Y0 Z0，夹爪完全张开位置=0。\n");

    const bool run_now = (argc == 2 && strcmp(argv[1], "run") == 0);
    if (argc > 2 || (argc == 2 && !run_now)) {
        printf("用法：cal 或 cal run\n");
        return 1;
    }

#if ROBOT_AUTO_RUN_AFTER_CALIBRATION
    return start_robot_task() == ESP_OK ? 0 : 1;
#else
    if (run_now) {
        return start_robot_task() == ESP_OK ? 0 : 1;
    }
    printf("已进入已校准状态。点位确认后输入 run。\n");
    return 0;
#endif
}

static int cmd_run(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return start_robot_task() == ESP_OK ? 0 : 1;
}

static int move_to_pose_name(const char *name)
{
    if (!robot_is_calibrated() || s_task_running) {
        printf("Need calibrated state and idle task before moving to a named pose.\n");
        return 1;
    }

    const int id = robot_pose_id_from_name(name);
    if (id < 0) {
        printf("Unknown pose: %s. Use poses to list all pose names.\n", name);
        return 1;
    }
    s_stop_requested = false;
    const esp_err_t err = move_named((robot_pose_id_t)id, &PROFILE_LIFT);
    if (err != ESP_OK) {
        printf("Move to %s failed: %s\n", name, esp_err_to_name(err));
        return 1;
    }
    cmd_status(0, NULL);
    return 0;
}

static int cmd_goto(int argc, char **argv)
{
    if (argc != 2) {
        printf("Usage: goto <pose_name>, for example: goto safe\n");
        return 1;
    }
    return move_to_pose_name(argv[1]);
}

static int cmd_pose_shortcut(int argc, char **argv)
{
    if (argc != 1) {
        printf("Usage: %s\n", argv[0]);
        return 1;
    }
    return move_to_pose_name(argv[0]);
}

static int cmd_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!s_task_running) {
        printf("当前没有正在运行的任务。\n");
        return 0;
    }
    s_stop_requested = true;
    printf("已请求停止。运动循环会在当前脉冲后退出，A4988 继续保持。\n");
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    const robot_pose_t pose = robot_get_current_pose();
    printf("校准=%s，等待从机CAL=%s，任务=%s，停止请求=%s，当前位置：",
           robot_is_calibrated() ? "是" : "否",
           s_waiting_for_slave_cal ? "是" : "否",
           s_task_running ? "运行中" : "空闲",
           s_stop_requested ? "是" : "否");
    print_pose(pose);
    printf("，夹爪=%ld\n", (long)robot_get_gripper_position());
    return 0;
}

static int cmd_jog(int argc, char **argv)
{
    if (argc != 3 || strlen(argv[1]) != 1U) {
        printf("用法：jog <x|y|z> <有符号步数>，例：jog y -50\n");
        return 1;
    }
    if (!robot_is_calibrated()) {
        printf("jog 使用逻辑坐标，必须先 cal。校准前请手动把机械臂放到 HOME。\n");
        return 1;
    }
    if (s_task_running) {
        printf("任务运行中不能 jog。\n");
        return 1;
    }

    int32_t steps = 0;
    if (!parse_i32(argv[2], &steps) || steps == 0 || labs(steps) > 1000) {
        printf("步数必须是 -1000 到 1000 之间的非零整数。\n");
        return 1;
    }

    s_stop_requested = false;
    const esp_err_t err = robot_jog_axis(argv[1][0], steps, &s_stop_requested);
    if (err != ESP_OK) {
        printf("jog 失败：%s（可能超过软件限位）\n", esp_err_to_name(err));
        return 1;
    }
    cmd_status(0, NULL);
    return 0;
}

static int cmd_graw(int argc, char **argv)
{
    if (argc != 2) {
        printf("用法：graw <有符号半步数>。此命令用于校准前寻找夹爪全开位置。\n");
        return 1;
    }
    if (s_task_running) {
        printf("任务运行中不能调整夹爪。\n");
        return 1;
    }

    int32_t steps = 0;
    if (!parse_i32(argv[1], &steps) || steps == 0 || labs(steps) > 500) {
        printf("原始夹爪步数必须是 -500 到 500 之间的非零整数。\n");
        return 1;
    }

    s_stop_requested = false;
    const esp_err_t err = robot_gripper_raw_step(steps, &s_stop_requested);
    robot_gripper_release_coils();
    if (err != ESP_OK) {
        printf("原始夹爪动作失败：%s\n", esp_err_to_name(err));
        return 1;
    }
    printf("原始夹爪动作完成。到达完全张开位置后输入 cal 将其定义为 0。\n");
    return 0;
}

static int cmd_gstep(int argc, char **argv)
{
    if (argc != 2) {
        printf("用法：gstep <有符号半步数>，例：gstep 50 或 gstep -50\n");
        return 1;
    }
    if (!robot_is_calibrated()) {
        printf("先将夹爪完全张开并输入 cal，再使用 gstep。\n");
        return 1;
    }
    if (s_task_running) {
        printf("任务运行中不能调整夹爪。\n");
        return 1;
    }

    int32_t steps = 0;
    if (!parse_i32(argv[1], &steps) || steps == 0 || labs(steps) > 950) {
        printf("夹爪步数必须是 -950 到 950 之间的非零整数。\n");
        return 1;
    }

    s_stop_requested = false;
    const esp_err_t err = robot_gripper_jog(steps, &s_stop_requested);
    if (err != ESP_OK) {
        printf("夹爪动作失败：%s（可能超过 0~%d 软件范围）\n",
               esp_err_to_name(err), ROBOT_GRIPPER_MAX_POSITION);
        return 1;
    }
    printf("夹爪当前位置=%ld\n", (long)robot_get_gripper_position());
    return 0;
}

static int cmd_grip(int argc, char **argv)
{
    if (argc != 2 || (strcmp(argv[1], "open") != 0 && strcmp(argv[1], "close") != 0)) {
        printf("用法：grip open 或 grip close\n");
        return 1;
    }
    if (!robot_is_calibrated() || s_task_running) {
        printf("需要已校准且任务处于空闲状态。\n");
        return 1;
    }

    const int32_t target = strcmp(argv[1], "open") == 0
        ? ROBOT_GRIPPER_OPEN_POSITION
        : ROBOT_GRIPPER_CLOSE_POSITION;
    s_stop_requested = false;
    const esp_err_t err = (target == ROBOT_GRIPPER_CLOSE_POSITION)
        ? close_grippers_synchronously()
        : open_grippers_synchronously();
    if (err != ESP_OK) {
        printf("夹爪动作失败：%s\n", esp_err_to_name(err));
        return 1;
    }
    if (target == ROBOT_GRIPPER_OPEN_POSITION) {
        robot_gripper_release_coils();
    }
    return 0;
}

static int cmd_espnow(int argc, char **argv)
{
    if (argc != 2 ||
        (strcmp(argv[1], "open") != 0 && strcmp(argv[1], "close") != 0)) {
        printf("用法：espnow open 或 espnow close\n");
        return 1;
    }
    if (s_task_running) {
        printf("自动搬运任务运行中，不能执行 ESP-NOW 调试命令。\n");
        return 1;
    }

    s_stop_requested = false;
    const bool open = strcmp(argv[1], "open") == 0;
    printf("ESP-NOW 测试：向从机发送 %s 命令并等待 ACK...\n",
           open ? "OPEN" : "CLOSE");

    const esp_err_t err = open
        ? espnow_master_open(&s_stop_requested)
        : espnow_master_close_and_wait(0, &s_stop_requested);
    if (err != ESP_OK) {
        printf("ESP-NOW %s 测试失败：%s\n",
               open ? "OPEN" : "CLOSE", esp_err_to_name(err));
        return 1;
    }

    printf("ESP-NOW %s 测试成功：已收到从机匹配的 ACK。\n",
           open ? "OPEN" : "CLOSE");
    return 0;
}

static int cmd_teach(int argc, char **argv)
{
    if (argc != 2) {
        printf("用法：teach <点位名>；输入 poses 查看全部点位名。\n");
        return 1;
    }
    if (!robot_is_calibrated() || s_task_running) {
        printf("需要已校准且任务处于空闲状态。\n");
        return 1;
    }

    const int id = robot_pose_id_from_name(argv[1]);
    if (id < 0) {
        printf("未知点位：%s\n", argv[1]);
        return 1;
    }

    s_poses[id] = robot_get_current_pose();
    printf("已将当前位置写入 %s：", g_pose_names[id]);
    print_pose(s_poses[id]);
    printf("。输入 save 才会永久保存。\n");
    return 0;
}

static int cmd_poses(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("\n当前点位表（单位：STEP 脉冲）：\n");
    for (int i = 0; i < POSE_COUNT; ++i) {
        printf("  %-12s  ", g_pose_names[i]);
        print_pose(s_poses[i]);
        printf("\n");
    }
    printf("\n");
    return 0;
}

static int cmd_save(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    const esp_err_t err = pose_storage_save(s_poses);
    if (err != ESP_OK) {
        printf("保存失败：%s\n", esp_err_to_name(err));
        return 1;
    }
    printf("点位已保存到 NVS，重新上电后会自动载入。\n");
    return 0;
}

static int cmd_defaults(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (s_task_running) {
        printf("任务运行中不能恢复默认点位。\n");
        return 1;
    }
    memcpy(s_poses, g_default_poses, sizeof(s_poses));
    printf("已恢复代码中的占位点位，但尚未写入 NVS。需要永久保存请输入 save。\n");
    return 0;
}

static int cmd_home(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!robot_is_calibrated() || s_task_running) {
        printf("需要已校准且任务处于空闲状态。\n");
        return 1;
    }
    s_stop_requested = false;
    const esp_err_t err = robot_move_to(s_poses[POSE_HOME], &PROFILE_LIFT, &s_stop_requested);
    return err == ESP_OK ? 0 : 1;
}

static int cmd_hold(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    robot_a4988_hold();
    printf("A4988 已使能保持。\n");
    return 0;
}

static int cmd_release(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (s_task_running) {
        printf("任务运行中禁止释放。先输入 stop 并等待任务退出。\n");
        return 1;
    }
    robot_a4988_release();
    robot_gripper_release_coils();
    printf("所有电机线圈已释放。注意机械臂可能因重力突然下落。\n");
    return 0;
}

static void register_command(const char *name,
                             const char *help,
                             esp_console_cmd_func_t function)
{
    const esp_console_cmd_t command = {
        .command = name,
        .help = help,
        .hint = NULL,
        .func = function,
        .argtable = NULL,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&command));
}

static void register_pose_shortcuts(void)
{
    for (int i = 0; i < POSE_COUNT; ++i) {
        if (i == POSE_HOME) {
            continue;
        }
        register_command(g_pose_names[i], "Move directly to this named pose", cmd_pose_shortcut);
    }
}

static void register_robot_commands(void)
{
    register_command("cal", "人工校准；cal run 可校准后立即执行任务", cmd_cal);
    register_command("run", "依次执行物块1->盒1、物块2->盒2、物块3->盒3", cmd_run);
    register_command("stop", "请求停止当前搬运任务", cmd_stop);
    register_command("status", "查看校准、任务、坐标及夹爪状态", cmd_status);
    register_command("jog", "单轴点动：jog <x|y|z> <有符号步数>", cmd_jog);
    register_command("graw", "校准前原始夹爪点动：graw <有符号半步数>", cmd_graw);
    register_command("gstep", "夹爪点动：gstep <有符号半步数>", cmd_gstep);
    register_command("grip", "夹爪开合：grip open|close", cmd_grip);
    register_command("espnow", "无线调试：espnow open|close（仅控制从机）", cmd_espnow);
    register_command("teach", "把当前位置写入点位：teach <点位名>", cmd_teach);
    register_command("poses", "列出全部点位和坐标", cmd_poses);
    register_command("save", "将点位表永久保存到 NVS", cmd_save);
    register_command("defaults", "恢复 robot_positions.c 中的占位点位", cmd_defaults);
    register_command("home", "返回 home 点位", cmd_home);
    register_command("hold", "使能 A4988 保持力", cmd_hold);
    register_command("release", "释放 A4988 与夹爪线圈", cmd_release);
}

static void start_console(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "robot> ";
    repl_config.max_cmdline_length = 256;

    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));
    register_robot_commands();
    register_command("goto", "Move to named pose: goto <pose_name>", cmd_goto);
    register_pose_shortcuts();
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}

void app_main(void)
{
    ESP_ERROR_CHECK(pose_storage_init());
    ESP_ERROR_CHECK(robot_motion_init());
    ESP_ERROR_CHECK(espnow_master_init());
    memset(s_position_colors, COLOR_EMPTY, sizeof(s_position_colors));
    s_workflow_queue = xQueueCreate(8, sizeof(workflow_event_t));
    ESP_ERROR_CHECK(s_workflow_queue == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    espnow_master_set_workflow_callback(workflow_event_received);
    ESP_ERROR_CHECK(xTaskCreate(workflow_task, "workflow", ROBOT_TASK_STACK_SIZE,
                                NULL, ROBOT_TASK_PRIORITY, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    const esp_err_t load_result = pose_storage_load(s_poses);
    if (load_result == ESP_OK) {
        ESP_LOGI(TAG, "已从 NVS 载入实机示教点位");
    } else {
        memcpy(s_poses, g_default_poses, sizeof(s_poses));
        ESP_LOGW(TAG, "未找到有效 NVS 点位，使用 robot_positions.c 中的占位坐标：%s",
                 esp_err_to_name(load_result));
    }

    print_startup_instructions();
    start_console();
    ESP_ERROR_CHECK(ble_console_init());
}
