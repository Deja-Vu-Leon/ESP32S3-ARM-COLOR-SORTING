#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef enum {
    OPENMV_COLOR_RED,
    OPENMV_COLOR_GREEN,
    OPENMV_COLOR_BLUE,
    OPENMV_COLOR_GRAY,
    OPENMV_COLOR_UNKNOWN,
    OPENMV_COMMAND_OK,
} openmv_color_t;

typedef void (*openmv_color_callback_t)(openmv_color_t color);

typedef struct {
    openmv_color_t position_color[4]; /* OPENMV_COLOR_UNKNOWN means unselected. */
} display_task_t;

typedef void (*display_task_callback_t)(const display_task_t *task);

/* Initializes UART1/OpenMV and UART2/display, then starts the OpenMV receive task. */
esp_err_t external_comms_init(openmv_color_callback_t color_callback,
                              display_task_callback_t task_callback);

/* Sends: Position:<1-4> Red:<n> Blue:<n> Green:<n> Gray:<n>\r\n */
esp_err_t display_send_color_counts(uint8_t position, uint32_t red, uint32_t blue,
                                    uint32_t green, uint32_t gray);

/* Sends raw ASCII text to the display UART. */
esp_err_t display_send_text(const char *text);
