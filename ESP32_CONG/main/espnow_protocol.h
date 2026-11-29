#pragma once

#include <stdint.h>

#define CLAW_ESPNOW_MAGIC       0x5242U
#define CLAW_ESPNOW_VERSION     1U
#define CLAW_CMD_CLOSE          1U
#define CLAW_CMD_OPEN           2U
#define CLAW_CMD_STOP           3U
#define CLAW_CMD_SERVO_GRAB     4U
#define CLAW_CMD_SERVO_RELEASE  5U
#define CLAW_ACK_CLOSE          0x81U
#define CLAW_ACK_OPEN           0x82U
#define CLAW_ACK_STOP           0x83U
#define CLAW_ACK_SERVO_GRAB     0x84U
#define CLAW_ACK_SERVO_RELEASE  0x85U

/* Slave-to-master workflow messages (protocol version 2). */
#define WORKFLOW_ESPNOW_VERSION  2U
#define WORKFLOW_CMD_CAL         0x20U
#define WORKFLOW_CMD_PICK        0x21U
#define WORKFLOW_CMD_RECOVER     0x22U
#define WORKFLOW_EVT_CAL_DONE    0xA0U
#define WORKFLOW_EVT_PICK_DONE   0xA1U

/* WORKFLOW_EVT_CAL_DONE uses position as the responding arm role. */
#define WORKFLOW_ARM_PICKER      1U
#define WORKFLOW_ARM_FEEDER      2U

/*
 * Feeder-arm messages.  They deliberately use the same version-2 envelope so
 * both arm controllers can share the existing ESP-NOW channel while ignoring
 * packet types that do not belong to them.
 *
 * A task is transferred as RESET, zero or more ITEM packets and COMMIT.  PLACE
 * is sent only when the slave is ready for the next block.  The feeder replies
 * with PLACED after the block has physically been released on the conveyor.
 */
#define FEEDER_CMD_TASK_RESET     0x30U
#define FEEDER_CMD_TASK_ITEM      0x31U
#define FEEDER_CMD_TASK_COMMIT    0x32U
#define FEEDER_CMD_PLACE          0x33U
#define FEEDER_EVT_PLACED         0xB0U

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
