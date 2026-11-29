# ESP32-S3 双机械臂颜色分拣系统

串口屏下发四个工位的颜色任务。供料臂按颜色取料并放上传送带，调度板接收 OpenMV 的颜色结果并用超声波检测物块到位，分拣臂把物块搬到目标工位，最后按颜色归入料盒。

## 固件目录

| 目录 | 用途 |
| --- | --- |
| [ESP32_CONG](ESP32_CONG) | 调度板，连接串口屏、OpenMV、超声波、OLED、传送带继电器和夹爪。 |
| [ESP32_ZHU_QU](ESP32_ZHU_QU) | 供料臂，从每种颜色的三个槽位依次取料。 |
| [ESP32_ZHU_FANG](ESP32_ZHU_FANG) | 分拣臂，从传送带搬运到工位并按颜色回收。 |
| [esp32s3_robot_pick_place](esp32s3_robot_pick_place) | 早期单臂搬运工程。 |
| [ESP32_DIANJI_TEST](ESP32_DIANJI_TEST) | 早期夹爪、传送带、串口屏和 OpenMV 联调工程。 |

## 编译和烧录

使用 ESP-IDF 6.0.2。在已加载 ESP-IDF 环境的终端中进入对应固件目录，分别编译和烧录三个主流程工程。将 `PORT` 替换为当前控制板的串口号，例如 `COM5`。

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

双臂使用逻辑零点。运行前先将机械臂放到约定的物理基准，示教并保存取放点位。串口屏进入结束页时，分拣臂开始单独执行回收流程。

硬件与消息顺序见 [双臂协作协议](ESP32_CONG/DUAL_ARM_PROTOCOL.md)。现场调试见 [供料臂 BLE 命令](ESP32_ZHU_QU/BLE_COMMANDS.md) 和 [分拣臂 BLE 命令](ESP32_ZHU_FANG/BLE_COMMANDS.md)。
