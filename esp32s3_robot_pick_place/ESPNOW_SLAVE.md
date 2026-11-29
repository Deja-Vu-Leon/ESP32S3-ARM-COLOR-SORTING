# ESP-NOW 从机对接协议

主从机都固定在 Wi-Fi 信道 1。主机广播一个 8 字节消息：

```c
typedef struct __attribute__((packed)) {
    uint16_t magic;       // 0x5242
    uint8_t version;      // 1
    uint8_t type;         // 1=CLOSE，0x81=ACK_CLOSE
    uint32_t sequence;    // ACK 必须原样返回
} robot_espnow_packet_t;
```

从机接收 `type == 1` 后应按以下顺序处理：

1. 将发送方 `src_addr` 加为 ESP-NOW peer（已经存在则跳过）。
2. 立即复制收到的消息，将 `type` 改为 `0x81`，单播回 `src_addr`。
3. 执行从机夹爪闭合动作。ACK 表示命令已可靠送达，不必等待夹爪完成；主机会在 ACK 后额外等待 10 秒。

从机初始化参数必须与主机一致：

```c
ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
ESP_ERROR_CHECK(esp_wifi_start());
ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
ESP_ERROR_CHECK(esp_now_init());
```

接收回调运行在 Wi-Fi 任务中，不要直接在回调内驱动电机。建议回调先回复 ACK，再用队列或任务通知唤醒夹爪控制任务。若同一 `sequence` 因主机重试而重复到达，从机仍需回复 ACK，但不要再次执行闭合动作。

