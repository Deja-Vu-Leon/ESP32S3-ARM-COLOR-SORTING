#pragma once

#include <stdint.h>

#define CLAW_ESPNOW_MAGIC       0x5242U
#define CLAW_ESPNOW_VERSION     1U
#define CLAW_CMD_CLOSE          1U
#define CLAW_CMD_OPEN           2U
#define CLAW_CMD_STOP           3U
#define CLAW_ACK_CLOSE          0x81U
#define CLAW_ACK_OPEN           0x82U
#define CLAW_ACK_STOP           0x83U

/* Slave-to-master workflow messages (protocol version 2). */
#define WORKFLOW_ESPNOW_VERSION  2U
#define WORKFLOW_CMD_CAL         0x20U
#define WORKFLOW_CMD_PICK        0x21U
#define WORKFLOW_CMD_RECOVER     0x22U
#define WORKFLOW_EVT_PICK_DONE   0xA1U

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t version;
    uint8_t type;
    uint32_t sequence;
} claw_espnow_packet_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t version;
    uint8_t type;
    uint32_t sequence;
    uint8_t position;
    uint8_t color;
} workflow_espnow_packet_t;

_Static_assert(sizeof(workflow_espnow_packet_t) == 10,
               "Master workflow protocol requires a 10-byte packet");
