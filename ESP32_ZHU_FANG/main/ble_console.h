#pragma once

#include "esp_err.h"

/* Start a BLE command service backed by the existing esp_console commands. */
esp_err_t ble_console_init(void);
void ble_console_notify_log(const char *text);
