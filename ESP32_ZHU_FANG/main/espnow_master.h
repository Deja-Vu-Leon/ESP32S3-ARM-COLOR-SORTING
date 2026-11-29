#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define ROBOT_ESPNOW_MAGIC 0x5242U
#define ROBOT_ESPNOW_VERSION 1U
#define ROBOT_ESPNOW_WORKFLOW_VERSION 2U
#define ROBOT_ESPNOW_CMD_CLOSE 1U
#define ROBOT_ESPNOW_CMD_OPEN 2U
#define ROBOT_ESPNOW_ACK_CLOSE 0x81U
#define ROBOT_ESPNOW_ACK_OPEN 0x82U
#define ROBOT_ESPNOW_MSG_CAL 0x20U
#define ROBOT_ESPNOW_MSG_PICK 0x21U
#define ROBOT_ESPNOW_MSG_RECOVER 0x22U
#define ROBOT_ESPNOW_MSG_CAL_DONE 0xA0U
#define ROBOT_ESPNOW_MSG_PICK_DONE 0xA1U
#define ROBOT_ESPNOW_ARM_ROLE_PICKER 1U
/* Master -> slave: all four stored positions have been color-sorted. */
#define ROBOT_ESPNOW_MSG_RECOVER_DONE 0xA2U

typedef struct __attribute__((packed)) { uint16_t magic; uint8_t version; uint8_t type; uint32_t sequence; } robot_espnow_packet_t;
typedef struct __attribute__((packed)) { uint16_t magic; uint8_t version; uint8_t type; uint32_t sequence; uint8_t position; uint8_t color; } robot_espnow_workflow_packet_t;
typedef void (*espnow_workflow_callback_t)(uint8_t type, uint32_t sequence,
                                           uint8_t position, uint8_t color);

esp_err_t espnow_master_init(void);
void espnow_master_set_workflow_callback(espnow_workflow_callback_t callback);
esp_err_t espnow_master_close_and_wait(uint32_t response_ms, volatile bool *stop_requested);
esp_err_t espnow_master_open(volatile bool *stop_requested);
esp_err_t espnow_master_send_cal_done(void);
esp_err_t espnow_master_send_pick_done(uint8_t position, uint8_t color);
esp_err_t espnow_master_send_recover_done(void);
