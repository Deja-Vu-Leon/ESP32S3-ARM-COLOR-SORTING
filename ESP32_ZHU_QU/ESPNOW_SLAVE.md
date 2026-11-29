# ESP-NOW 从机对接说明（供料臂）

供料机械臂与从机均固定使用 Wi-Fi 信道 1。完整工作流见
`WORKFLOW_PROTOCOL.md`。

供料夹爪不是本机的步进夹爪：它是连接在从机 GPIO7 上的 SG90。供料臂发送
`SERVO_GRAB=0x04` 或 `SERVO_RELEASE=0x05`，从机分别回复 `0x84`、`0x85`，
且 ACK 必须回显原 sequence。供料臂会等待匹配 ACK，并在超时时重试。

从机应对相同 sequence 的 SG90 重复命令只回 ACK，不重复驱动舵机。工作流消息使用
version 2 的 10 字节包，SG90 控制使用 version 1 的 8 字节包，两者不可混用。
