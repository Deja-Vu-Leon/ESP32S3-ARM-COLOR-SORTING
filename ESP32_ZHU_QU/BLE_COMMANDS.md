# 手机 BLE 控制说明

设备广播名仍为 `ESP32S3-ROBOT`。BLE 命令与串口控制台命令一致，主要用于供料臂
点位示教和现场诊断；自动供料由从机 ESP-NOW 工作流触发。

## 常用命令

| 命令 | 作用 |
| --- | --- |
| `status` | 查看零点、点位可用状态、任务提交状态及下一 Position |
| `cal` | 将当前物理基准位设为逻辑零点，张开 SG90 并发送 `CAL_DONE(role=2)` |
| `stop` | 请求停止当前机械臂动作 |
| `home` | 返回已示教的 HOME 点位 |
| `grip open/close` | 无线控制从机 GPIO7 上的 SG90 释放/抓取 |
| `espnow open/close` | 同上，用于 ESP-NOW ACK 调试 |
| `jog x 100` | X/Y/Z 单轴点动，支持负数 |
| `goto red1_above` | 移动到任意命名点位 |
| `teach red1_pick` | 将当前位置写入指定点位（尚未持久化） |
| `poses` | 列出 12 个库存槽、传送带及安全点位 |
| `save` | 保存点位到 NVS，并允许自动 `PLACE` |
| `defaults` | 恢复占位坐标，同时禁止自动 `PLACE`，直至重新 `save` |
| `hold/release` | 使能或释放 A4988；释放时机械臂可能因重力下落 |

`run` 不会启动旧版三物块搬运，只会提示任务应由
`TASK_RESET/TASK_ITEM/TASK_COMMIT/PLACE` 工作流驱动。

## 安全提示

固件无原点限位开关，收到 `CAL` 时无法自动搜索机械原点。上电前必须把机械臂置于
约定零点。NVS 点位版本已升级，必须重新示教并 `save` 后才会响应 `PLACE`。

BLE 当前没有配对密码或应用层鉴权。首次调试应保持急停/断电方式可用，并清空运动范围。
