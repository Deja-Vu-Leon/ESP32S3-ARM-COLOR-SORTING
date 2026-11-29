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

static const char *TAG = "FEEDER_ARM";

static robot_pose_t s_poses[POSE_COUNT];
static volatile bool s_task_running;
static volatile bool s_stop_requested;
static volatile bool s_waiting_for_slave_cal;
typedef struct { uint8_t type, position, color; } workflow_event_t;
static QueueHandle_t s_workflow_queue;
static uint8_t s_task_colors[4];
static uint8_t s_task_count;
static uint8_t s_next_position;
static uint8_t s_next_slot[4];
static bool s_task_committed;
static bool s_poses_ready;
#define COLOR_EMPTY 0xffU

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

/* Return the first populated Position strictly after after_position.
 * Positions are 1..4; 5 means that no later task exists. */
static uint8_t find_next_task_position(uint8_t after_position)
{
    for (uint8_t index = after_position; index < 4U; ++index) {
        if (s_task_colors[index] != COLOR_EMPTY) {
            return index + 1U;
        }
    }
    return 5U;
}

static void print_pose(robot_pose_t pose)
{
    printf("X=%ld, Y=%ld, Z=%ld",
           (long)pose.x, (long)pose.y, (long)pose.z);
}

static void print_startup_instructions(void)
{
    printf("\n============================================================\n");
    printf(" ESP32-S3 供料机械臂：12 槽位 -> 传送带\n");
    printf("============================================================\n");
    printf("本项目没有原点限位开关，因此每次上电必须执行一次人工零点校准。\n\n");
    printf("校准步骤：\n");
    printf("  1. 清空机械臂运动范围，确认急停/断电方式可用；\n");
    printf("  2. 断开 A4988 保持力后，把机械臂放到安全 HOME 姿态；\n");
    printf("  3. 输入 cal，将当前位置设为 X=0,Y=0,Z=0，并初始化远端 SG90 为张开；\n");
    printf("  4. 依次示教 red1..gray3 的 above/pick 及 conveyor_above/place；\n");
    printf("  5. 点位未全部示教并 save 前，不要启动自动供料。\n\n");
    printf("自动流程由从机的 CAL/TASK_*/PLACE 指令驱动。\n");
    printf("常用命令：help、cal、jog x 100、teach red1_pick、poses、save、stop\n");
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
    return espnow_master_servo_grab(&s_stop_requested);
}

static esp_err_t open_grippers_synchronously(void)
{
    return espnow_master_servo_release(&s_stop_requested);
}

static esp_err_t pick_and_place(robot_pose_id_t object_above,
                                robot_pose_id_t object_pick,
                                robot_pose_id_t box_above,
                                robot_pose_id_t box_place,
                                int index)
{
    ESP_LOGI(TAG, "========== 开始搬运物块 %d =========", index);

    /* 取物起始路径：从 BACK（校准零点）先到 HOME，再到 SAFE，最后到目标点。 */
    esp_err_t err = move_named(POSE_HOME, &PROFILE_LIFT);
    if (err != ESP_OK) return err;

    err = move_named(POSE_SAFE, &PROFILE_NORMAL);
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
    vTaskDelay(pdMS_TO_TICKS(ROBOT_AFTER_RELEASE_MS));

    err = move_named(box_above, &PROFILE_LIFT);
    if (err != ESP_OK) return err;

    err = move_named(POSE_SAFE, &PROFILE_NORMAL);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "========== 物块 %d 搬运完成 =========", index);
    vTaskDelay(pdMS_TO_TICKS(ROBOT_BETWEEN_OBJECTS_MS));
    return ESP_OK;
}

static void workflow_event_received(uint8_t type, uint8_t position, uint8_t color)
{
    workflow_event_t event = {.type = type, .position = position, .color = color};
    if (type == ROBOT_ESPNOW_MSG_CAL) {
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
        if (event.type == ROBOT_ESPNOW_MSG_CAL) {
            s_task_running = true;
            s_stop_requested = false;
            robot_a4988_hold();
            robot_set_calibrated_zero();
            memset(s_task_colors, COLOR_EMPTY, sizeof(s_task_colors));
            memset(s_next_slot, 0, sizeof(s_next_slot));
            s_task_count = 0;
            s_next_position = 0;
            s_task_committed = false;
            esp_err_t err = open_grippers_synchronously();
            if (err == ESP_OK) err = espnow_master_send_cal_done();
            s_waiting_for_slave_cal = err != ESP_OK;
            s_task_running = false;
            ble_console_notify_log(err == ESP_OK
                ? "CAL complete: feeder role=2 CAL_DONE sent"
                : "ERROR: CAL initialization failed; CAL_DONE not sent");
            continue;
        }
        if (s_waiting_for_slave_cal || !robot_is_calibrated()) {
            ble_console_notify_log("ERROR: feeder command ignored before successful CAL");
            continue;
        }
        if (event.type == ROBOT_ESPNOW_MSG_TASK_RESET) {
            memset(s_task_colors, COLOR_EMPTY, sizeof(s_task_colors));
            memset(s_next_slot, 0, sizeof(s_next_slot));
            s_task_count = 0;
            s_next_position = 0;
            s_task_committed = false;
            ble_console_notify_log("TASK_RESET: feeder plan and inventory cursor cleared");
            continue;
        }
        if (event.type == ROBOT_ESPNOW_MSG_TASK_ITEM) {
            if (s_task_committed) {
                ble_console_notify_log("ERROR: TASK_ITEM received after TASK_COMMIT");
            } else {
                s_task_colors[event.position - 1] = event.color;
                ble_console_notify_log("TASK_ITEM stored");
            }
            continue;
        }
        if (event.type == ROBOT_ESPNOW_MSG_TASK_COMMIT) {
            uint8_t counts[4] = {0};
            uint8_t actual_count = 0;
            bool valid = event.position > 0 && event.position <= 4;
            for (uint8_t index = 0; index < 4U && valid; ++index) {
                const uint8_t color = s_task_colors[index];
                if (color == COLOR_EMPTY) {
                    continue;
                }
                valid = color <= 3U && ++counts[color] <= 3U;
                ++actual_count;
            }
            valid = valid && actual_count == event.position;
            if (!valid) {
                ble_console_notify_log("ERROR: TASK_COMMIT rejected (missing item/count/color stock)");
            } else {
                s_task_count = actual_count;
                s_next_position = find_next_task_position(0);
                s_task_committed = true;
                ble_console_notify_log("TASK_COMMIT accepted; feeder ready");
            }
            continue;
        }
        if (event.type != ROBOT_ESPNOW_MSG_PLACE) continue;
        if (!s_poses_ready) {
            ble_console_notify_log("ERROR: PLACE blocked until all feeder poses are taught and saved");
            continue;
        }
        if (!s_task_committed || event.position > s_task_count ||
            s_task_colors[event.position - 1] != event.color) {
            ble_console_notify_log("ERROR: PLACE does not match committed task");
            continue;
        }
        if (event.position < s_next_position) {
            (void)espnow_master_send_placed(event.position, event.color);
            continue;
        }
        if (event.position != s_next_position || s_next_slot[event.color] >= 3) {
            ble_console_notify_log("ERROR: PLACE out of order or color inventory exhausted");
            continue;
        }

        const uint8_t slot = s_next_slot[event.color];
        const robot_pose_id_t source_above = (robot_pose_id_t)(POSE_RED1_ABOVE + (event.color * 3U + slot) * 2U);
        const robot_pose_id_t source_pick = (robot_pose_id_t)(source_above + 1);
        s_task_running = true;
        s_stop_requested = false;
        robot_a4988_hold();
        char message[80];
        snprintf(message, sizeof(message), "PLACE pos=%u color=%u from inventory slot=%u",
                 event.position, event.color, slot + 1U);
        ble_console_notify_log(message);
        esp_err_t err = pick_and_place(source_above, source_pick,
                                       POSE_CONVEYOR_ABOVE, POSE_CONVEYOR_PLACE,
                                       event.position);
        if (err == ESP_OK) err = move_named(POSE_HOME, &PROFILE_LIFT);
        if (err == ESP_OK) {
            /* Commit physical inventory before radio reporting. A failed send must
             * never make a retried PLACE pick a second block. */
            ++s_next_slot[event.color];
            s_next_position = find_next_task_position(event.position);
            err = espnow_master_send_placed(event.position, event.color);
            ble_console_notify_log(err == ESP_OK
                ? "PLACED sent"
                : "ERROR: block placed but PLACED send failed; retry will only resend status");
        } else {
            ble_console_notify_log("ERROR: feeder action failed; PLACED not sent");
        }
        robot_a4988_hold();
        s_task_running = false;
    }
}

static int cmd_cal(int argc, char **argv)
{
    (void)argv;
    if (argc != 1) {
        printf("用法：cal\n");
        return 1;
    }
    if (s_task_running) {
        printf("任务运行中不能校准。先输入 stop。\n");
        return 1;
    }

    robot_set_calibrated_zero();
    robot_a4988_hold();
    s_stop_requested = false;
    esp_err_t err = open_grippers_synchronously();
    if (err == ESP_OK) err = espnow_master_send_cal_done();
    s_waiting_for_slave_cal = err != ESP_OK;
    printf(err == ESP_OK
        ? "校准完成：当前位置=X0,Y0,Z0，SG90 已张开，已发送 CAL_DONE(role=2)。\n"
        : "本地零点已设置，但 SG90 初始化或 CAL_DONE 发送失败：%s\n",
        esp_err_to_name(err));
    return err == ESP_OK ? 0 : 1;
}

static int cmd_run(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("供料任务由从机的 TASK_RESET/TASK_ITEM/TASK_COMMIT/PLACE 指令驱动。\n");
    return 0;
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
    printf("，点位可用=%s，任务提交=%s，下一Position=%u/%u\n",
           s_poses_ready ? "是" : "否", s_task_committed ? "是" : "否",
           s_next_position, s_task_count);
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

    s_stop_requested = false;
    const bool open = strcmp(argv[1], "open") == 0;
    const esp_err_t err = !open
        ? close_grippers_synchronously()
        : open_grippers_synchronously();
    if (err != ESP_OK) {
        printf("夹爪动作失败：%s\n", esp_err_to_name(err));
        return 1;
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
    printf("ESP-NOW 测试：向从机发送 SG90_%s 并等待 ACK...\n",
           open ? "RELEASE" : "GRAB");

    const esp_err_t err = open
        ? espnow_master_servo_release(&s_stop_requested)
        : espnow_master_servo_grab(&s_stop_requested);
    if (err != ESP_OK) {
        printf("ESP-NOW %s 测试失败：%s\n",
               open ? "OPEN" : "CLOSE", esp_err_to_name(err));
        return 1;
    }

    printf("ESP-NOW SG90_%s 测试成功：已收到匹配 ACK。\n",
           open ? "RELEASE" : "GRAB");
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
    s_poses_ready = false;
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
    s_poses_ready = true;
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
    s_poses_ready = false;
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
    register_command("cal", "人工零点校准、张开 SG90 并发送 CAL_DONE(role=2)", cmd_cal);
    register_command("run", "说明自动供料的工作流入口", cmd_run);
    register_command("stop", "请求停止当前搬运任务", cmd_stop);
    register_command("status", "查看校准、任务、坐标及夹爪状态", cmd_status);
    register_command("jog", "单轴点动：jog <x|y|z> <有符号步数>", cmd_jog);
    register_command("grip", "远端 SG90：grip open|close", cmd_grip);
    register_command("espnow", "无线调试 SG90：espnow open|close", cmd_espnow);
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
    memset(s_task_colors, COLOR_EMPTY, sizeof(s_task_colors));
    s_next_position = 0;
    s_waiting_for_slave_cal = true;
    s_workflow_queue = xQueueCreate(12, sizeof(workflow_event_t));
    ESP_ERROR_CHECK(s_workflow_queue == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    espnow_master_set_workflow_callback(workflow_event_received);
    ESP_ERROR_CHECK(xTaskCreate(workflow_task, "workflow", ROBOT_TASK_STACK_SIZE,
                                NULL, ROBOT_TASK_PRIORITY, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    const esp_err_t load_result = pose_storage_load(s_poses);
    if (load_result == ESP_OK) {
        s_poses_ready = true;
        ESP_LOGI(TAG, "已从 NVS 载入实机示教点位");
    } else {
        memcpy(s_poses, g_default_poses, sizeof(s_poses));
        s_poses_ready = false;
        ESP_LOGW(TAG, "未找到有效 NVS 点位，使用 robot_positions.c 中的占位坐标：%s",
                 esp_err_to_name(load_result));
    }

    print_startup_instructions();
    start_console();
    ESP_ERROR_CHECK(ble_console_init());
}
