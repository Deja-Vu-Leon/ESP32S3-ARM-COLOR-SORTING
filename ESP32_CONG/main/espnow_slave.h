#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef esp_err_t (*claw_wireless_handler_t)(uint8_t command);
typedef void (*workflow_master_event_handler_t)(uint8_t type, uint8_t position, uint8_t color);

esp_err_t espnow_slave_init(claw_wireless_handler_t handler);
void espnow_slave_set_workflow_handler(workflow_master_event_handler_t handler);
esp_err_t espnow_slave_send_workflow(uint8_t type, uint8_t position, uint8_t color);
