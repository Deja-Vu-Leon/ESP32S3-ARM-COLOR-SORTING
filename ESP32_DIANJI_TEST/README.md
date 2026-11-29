# ESP32-S3 夹爪、传送带与颜色统计控制器

保留 ESP-NOW 夹爪控制，新增传送带继电器以及独立封装的 OpenMV / 串口屏通信模块。

## 从机完整工作流程

本 ESP32-S3 是从机；串口屏和 OpenMV 均连接到从机，另一块 ESP32-S3 是机械臂主机。

1. 串口屏发送四个 Position 的颜色任务，并以终止帧结束。
2. 从机接收终止帧后，ESP-NOW 广播 `CAL` 请求主机校准；随后启动传送带并向串口屏发送 `page(classify);\r\n`。
3. 从机等待 OpenMV 发送 `OK`；在此之前任何颜色识别结果均不参与任务。
4. OpenMV 发送 `RED`、`GREEN`、`BLUE` 或 `GRAY/GREY` 时，从机只接受尚未完成 Position 所需的颜色。
5. 从机等待 5 秒使物块到达抓取位置，停止传送带，并通过 ESP-NOW 广播 `PICK(position,color)`。
6. 主机移动机械臂到抓取位后，向从机发送 `CLOSE`；夹爪电机由从机的 ULN2003（GPIO3/4/5/6）闭合控制。主机移动至放置位后，向从机发送 `OPEN`；从机控制夹爪张开。
7. 主机确认物品已放置、夹爪已张开后，必须回传 `PICK_DONE(position,color)`；从机收到匹配回执后为该 Position 计次并重启传送带。
8. 全部已选择 Position 完成后，从机停止传送带、广播 `RECOVER` 让主机执行回收、向串口屏发送 `page(over);\r\n`，再清空任务数据并等待下一次任务。

未选择的 Position 不参与完成条件；重复颜色、非任务颜色和 `UNKNOW` 都不会触发抓取。

### ESP-NOW 工作流协议（从机 ↔ 主机）

工作流包使用原有 magic `0x5242`、版本 `2`，并额外携带 `position` 与 `color`。从机当前使用广播发送，适合仅有一台主机的实验环境。

| 消息 | type | 方向 | position / color |
| --- | --- | --- | --- |
| `CAL` | `0x20` | 从机 → 主机 | `0 / 0` |
| `PICK` | `0x21` | 从机 → 主机 | 位置 `1–4` / 颜色枚举 |
| `RECOVER` | `0x22` | 从机 → 主机 | `0 / 0` |
| `PICK_DONE` | `0xA1` | 主机 → 从机 | 必须原样回传当前 `PICK` 的 position、color |

颜色枚举：`RED=0`、`GREEN=1`、`BLUE=2`、`GRAY=3`。主机必须实现 `PICK_DONE` 回传，否则从机会保持停带并等待。

夹爪动作继续使用原有版本 `1` 的 ESP-NOW 控制包；主机按此顺序发送并等待从机 ACK：

| 动作时机 | 主机发送 | 从机行为 | ACK |
| --- | --- | --- | --- |
| 机械臂到达抓取位置 | `CLOSE (0x01)` | 夹爪电机持续闭合 | `ACK_CLOSE (0x81)` |
| 机械臂到达放置位置 | `OPEN (0x02)` | 夹爪电机张开默认步数后停止 | `ACK_OPEN (0x82)` |
| 异常或急停 | `STOP (0x03)` | 停止并释放 ULN2003 输出 | `ACK_STOP (0x83)` |

主机只能在收到 `ACK_OPEN` 并确认物品已放置后发送版本 `2` 的 `PICK_DONE`。`PICK_DONE` 不是夹爪动作命令，而是允许从机重启传送带的工作流完成回执。

## 引脚与通信参数

所有 GPIO 为 3.3 V 逻辑电平，外设必须共地。

| 功能 | ESP32-S3 引脚 | 连接说明 |
| --- | --- | --- |
| 传送带继电器 | GPIO8 | 高电平运行、低电平停止；上电默认低电平。 |
| OpenMV UART1 RX | GPIO15 | 接 OpenMV TX。 |
| OpenMV UART1 TX | GPIO16 | 接 OpenMV RX。 |
| 串口屏 UART2 RX | GPIO17 | 接串口屏 TX。 |
| 串口屏 UART2 TX | GPIO18 | 接串口屏 RX。 |
| 夹爪 ULN2003 | GPIO3/4/5/6 | 分别连接 IN1/IN2/IN3/IN4。 |

OpenMV 与串口屏均为 `115200, 8N1`，无硬件流控。UART 引脚和波特率集中在 [external_comms.c](main/external_comms.c) 顶部宏中。

## 独立通信模块

[external_comms.c](main/external_comms.c) / [external_comms.h](main/external_comms.h) 负责：

- 初始化 OpenMV UART1 和串口屏 UART2；
- 逐行接收 OpenMV 指令并解析；
- 通过回调把颜色事件交给 `main.c`；
- 按固定格式发送颜色统计到串口屏。

这样 `main.c` 不再直接处理 UART 收发，只维护当前工位的颜色计数和业务动作。

## 串口屏通信测试

串口屏作为上位机。每条指令必须以 `-prints:` 开头、以 `;` 结尾，使用 `位置,颜色` 格式设置该位置要放置的颜色：

```text
-prints:1,red;
-prints:2,blue;
-prints:4,grey
-prints:$
;
```

位置可为 `1` 到 `4`；颜色必须使用小写完整单词：`red`、`green`、`blue`、`grey`。`grey` 指令末尾**不带** `;`，以其后的换行表示该条指令结束；其他颜色指令必须保留末尾 `;`。未发送位置指令的位置保持为空（不放置物块）。结束帧先发送 `-prints:$`，再在**下一行**发送 `;`。只有接收到 `;` 后，ESP32-S3 才会执行本组任务结束操作；因此 `$` 后尚未收到 `;` 时，不会打印终端信息或触发后续任务。

完整任务结束后，ESP32-S3 会在终端打印：

```text
串口屏OK
```

并打印四个 Position 当前选择的颜色，便于确认串口屏通信。相同 Position 的后续颜色指令会覆盖前一条选择。

收到 `-prints:$` 下一行的 `;` 后，串口屏回传时序为：打印 `串口屏OK` 后等待 4 秒，发送 `page(classify);\r\n`；再等待 2 秒，发送 `page(over);\r\n`。

### 开机串口屏信号检测

开机后终端会显示正在等待 UART2（GPIO17 RX）的串口屏信号。串口屏首次发送任意字节时，终端自动打印 `Serial display signal detected`，随后按正常协议处理该数据。该检测依赖串口屏主动发送数据；仅接通 TX/RX/GND 而没有任何发送数据时，软件无法判断对端是否在线。

## OpenMV → ESP32-S3 指令

OpenMV 每条指令以 `\n` 或 `\r\n` 结尾，必须严格使用以下五种大写字符串：

| 指令 | ESP32-S3 行为 |
| --- | --- |
| `RED\n` | 若当前 Position 仍需红色，则进入 5 秒运输等待；否则忽略。 |
| `GREEN\n` | 若当前 Position 仍需绿色，则进入 5 秒运输等待；否则忽略。 |
| `BLUE\n` | 若当前 Position 仍需蓝色，则进入 5 秒运输等待；否则忽略。 |
| `GRAY\n` | 若当前 Position 仍需灰色，则进入 5 秒运输等待；否则忽略。 |
| `UNKNOW\n` | 忽略，不计数、不等待、不抓取。 |
| `OK\n` | OpenMV 启动完成；若从机正等待视觉启动，则开始颜色分拣。 |

OpenMV MicroPython 示例：

```python
uart.write("RED\n")
# 可替换为 GREEN、BLUE、GRAY 或 UNKNOW
```

### OpenMV 通信测试

无需先下发串口屏任务，固件上电后五类测试计数均为 `0`。每收到一条 OpenMV 指令，终端立即打印累计结果，例如收到两次 `RED` 和一次 `BLUE` 后：

```text
OpenMV counts: RED=2 GREEN=0 BLUE=1 GRAY=0 UNKNOW=0
```

该测试计数仅用于确认 OpenMV 与 ESP32-S3 串口通信，重启 ESP32-S3 后清零；它不影响 Position 的抓取任务计数。

## ESP32-S3 → 串口屏格式

每个需要抓取的物块等待运输 5 秒后，ESP32-S3 对该颜色计数并向串口屏发送一行 ASCII 文本：

```text
Position:1 Red:3 Blue:2 Green:5 Gray:1\r\n
```

字段格式固定如下：

```text
Position:1/2/3/4 Red:<红色数量> Blue:<蓝色数量> Green:<绿色数量> Gray:<灰色数量>\r\n
```

`Position` 是当前统计工位。固件为 Position 1–4 分别保存一套红、蓝、绿、灰计数。现阶段物块到达抓取点时仅记录日志；按要求，暂不发送 ESP-NOW 抓取请求。

```text
position 1
position 2
position 3
position 4
```

## 控制台命令

```text
conveyor on       # GPIO8 输出高电平，传送带运行
conveyor off      # GPIO8 输出低电平，传送带停止
position <1-4>    # 手动切换当前颜色统计工位并刷新串口屏
status            # 查看夹爪和传送带状态
pins              # 查看引脚映射
```

原有夹爪命令仍可用：`open [steps]`、`close`、`stop`、`steps <n>`、`speed <us>`。ESP-NOW 使用信道 1，命令为 `CLOSE (0x01)`、`OPEN (0x02)`、`STOP (0x03)`。

> 若继电器模块是低电平触发，请反转 `conveyor_set_running()` 内的输出逻辑；当前实现严格对应“高电平运行、低电平停止”。
