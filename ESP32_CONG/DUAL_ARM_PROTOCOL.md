# 双机械臂工作流与 ESP-NOW 协议

本仓库固件运行在从机 ESP32-S3 上。从机连接串口屏、OpenMV、HC-SR05、传送带继电器和原机械臂夹爪；两台机械臂主机都通过 ESP-NOW 与从机通信，固定使用信道 1。

## 完整流程

1. 串口屏通过 UART2 下发最多四个 `position,color`，结束帧到达后从机校验任务。每种颜色最多选择 3 次，与供料区每色 3 块的库存一致。
2. 从机保持传送带停止并广播一次 `CAL`。两台机械臂同时执行回零和初始化；原机械臂完成后回 `CAL_DONE(role=1)`，供料机械臂完成后回 `CAL_DONE(role=2)`。
3. 从机收到两个 `CAL_DONE` 后，才向供料机械臂依次发送 `TASK_RESET`、全部 `TASK_ITEM`、`TASK_COMMIT`，然后按 Position 1 到 4 的顺序发送 `PLACE(position,color)`。供料机械臂从初始 12 块物料中取出对应颜色，放到传送带并释放后回传 `PLACED(position,color)`。
4. 从机收到严格匹配的 `PLACED` 后打开传送带，等待 OpenMV 通过 UART1 回传当前目标颜色。其他颜色不会推进状态机。
5. 颜色确认后，从机开始轮询 HC-SR04。距离连续 3 次小于等于 10 cm 时认为物块到达；传送带继续运行 1500 ms 后停止。
6. 从机使用原协议向原机械臂发送 `PICK(position,color)`。原机械臂的抓取、夹爪 `CLOSE/OPEN` 以及 `PICK_DONE` 流程保持不变。
7. 收到匹配的 `PICK_DONE` 后，从机请求供料机械臂放置下一块。所有 Position 完成后，向原机械臂发送 `RECOVER`，并通知串口屏进入结束页。

## 协议包

所有工作流消息都沿用 10 字节 `workflow_espnow_packet_t`：magic `0x5242`、version `2`、type、sequence、position、color。颜色枚举为 `RED=0`、`GREEN=1`、`BLUE=2`、`GRAY=3`。

| 消息 | type | 方向 | 字段 |
| --- | --- | --- | --- |
| `CAL` | `0x20` | 从机 → 两台机械臂 | `0,0`，两台机械臂同时初始化 |
| `CAL_DONE` | `0xA0` | 两台机械臂 → 从机 | `position=1` 原机械臂；`position=2` 供料机械臂；`color=0` |
| `TASK_RESET` | `0x30` | 从机 → 供料机械臂 | `0,0`，清除旧任务 |
| `TASK_ITEM` | `0x31` | 从机 → 供料机械臂 | `position,color` |
| `TASK_COMMIT` | `0x32` | 从机 → 供料机械臂 | `position=有效任务数` |
| `PLACE` | `0x33` | 从机 → 供料机械臂 | 本次应放置的 `position,color` |
| `PLACED` | `0xB0` | 供料机械臂 → 从机 | 原样回传 `position,color` |

原机械臂继续使用 `PICK=0x21`、`RECOVER=0x22`、`PICK_DONE=0xA1`，夹爪控制包版本 1 也没有变化。两台机械臂都必须处理 `CAL=0x20`，并且只有在真实回零和初始化动作完成后才能发送各自的 `CAL_DONE=0xA0`。

## 取料夹爪 SG90 无线控制

取料夹爪沿用已经配置的 SG90 `GPIO7`，使用原有 8 字节
`claw_espnow_packet_t`（magic `0x5242`、version `1`）。发送端每次命令应使用新的
`sequence`，收到相同 sequence 的重复包时，从机只回 ACK，不重复执行舵机动作。

| 动作 | 命令 type | 默认舵机角度 | ACK type |
| --- | --- | --- | --- |
| 抓取/夹紧 | `SERVO_GRAB=0x04` | 0° | `ACK_SERVO_GRAB=0x84` |
| 释放/张开 | `SERVO_RELEASE=0x05` | 180° | `ACK_SERVO_RELEASE=0x85` |

抓取和释放角度由 `main/main.c` 中的 `FEEDER_GRIPPER_GRAB_ANGLE` 和
`FEEDER_GRIPPER_RELEASE_ANGLE` 控制。如果实际机构方向相反，交换这两个值即可。
原机械臂的步进夹爪仍使用 `CLOSE=0x01`、`OPEN=0x02`、`STOP=0x03`，互不影响。

## 现场标定

在 `main/main.c` 顶部修改以下宏：

- `OBJECT_DETECT_DISTANCE_CM`：物块到位阈值，默认 10 cm。
- `OBJECT_DETECT_SAMPLES`：连续命中次数，默认 3 次，用于抑制误触发。
- `ULTRASONIC_POLL_MS`：测距周期，默认 60 ms。
- `CONVEYOR_SETTLE_MS`：到位后继续运行时间，默认 1500 ms。

当前沿用项目原有广播发送方式。两台机械臂必须只处理各自的消息 type，并对重复的 sequence 做幂等处理；正式设备建议进一步配置两台主机的固定 MAC 并改为单播和 ACK/重试。
