# 供料机械臂工作流

本固件是 `DUAL_ARM_PROTOCOL.md` 中的供料机械臂（role=2）。ESP-NOW 固定使用
信道 1，工作流包为 10 字节：`magic=0x5242`、`version=2`、`type`、
`sequence`、`position`、`color`。颜色值为 RED=0、GREEN=1、BLUE=2、GRAY=3。

## 接收与发送

| 方向 | type | 含义 |
| --- | --- | --- |
| 从机 → 供料臂 | `0x20 CAL` | 软件零点初始化并张开远端 SG90 |
| 供料臂 → 从机 | `0xA0 CAL_DONE` | `position=2,color=0` |
| 从机 → 供料臂 | `0x30 TASK_RESET` | 清除旧任务及库存游标 |
| 从机 → 供料臂 | `0x31 TASK_ITEM` | 保存 `position,color` |
| 从机 → 供料臂 | `0x32 TASK_COMMIT` | `position=任务数`，校验任务及每色库存上限 |
| 从机 → 供料臂 | `0x33 PLACE` | 从对应颜色的下一槽取料并放到传送带 |
| 供料臂 → 从机 | `0xB0 PLACED` | 动作成功后原样回传 `position,color` |

相同 `sequence/type` 的重复工作流包不会重复执行机械动作；已完成的重复 `CAL`
或 `PLACE` 会重发相应完成消息。不同 sequence 的已完成 Position 也只会重发
`PLACED`。`PLACE` 必须与已提交任务一致，并按实际存在的 Position 递增；允许
`{1,4}`、`{3,4}` 等中间 Position 为空的稀疏任务。

## SG90 夹爪

SG90 安装在从机 GPIO7，由供料臂发送 8 字节 v1 命令控制：

| 动作 | 命令 | ACK |
| --- | --- | --- |
| 抓取 | `SERVO_GRAB=0x04` | `0x84` |
| 释放 | `SERVO_RELEASE=0x05` | `0x85` |

每次命令生成新的 sequence，最多按 `ROBOT_ESPNOW_SEND_RETRIES` 重试。抓取 ACK
后额外等待 `ROBOT_ESPNOW_RESPONSE_TIME_MS`，确保舵机夹紧后再抬升。

## 必须示教的点位

库存区每色 3 个槽位，每槽包含 `above` 和 `pick`：

- `red1_above/red1_pick` ... `red3_above/red3_pick`
- `green1_above/green1_pick` ... `green3_above/green3_pick`
- `blue1_above/blue1_pick` ... `blue3_above/blue3_pick`
- `gray1_above/gray1_pick` ... `gray3_above/gray3_pick`
- `conveyor_above/conveyor_place`、`safe`、`home`

代码里的坐标只是占位值，其中部分为零。NVS 点位格式已升级到 version 4，旧项目点位
不会被误用。只有重新示教并执行 `save` 后，固件才允许响应 `PLACE`。

本机械臂没有原点限位开关。上电及收到 `CAL` 前，机械臂必须已经处于约定的物理零点；
`CAL` 的“回零”是将当前位置设为逻辑零点并初始化 SG90，并不具备自动寻找机械原点的能力。
