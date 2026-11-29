#include "external_comms.h"

#include <stdbool.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define OPENMV_UART_NUM UART_NUM_1
#define OPENMV_UART_RX_GPIO GPIO_NUM_15
#define OPENMV_UART_TX_GPIO GPIO_NUM_16
#define DISPLAY_UART_NUM UART_NUM_2
#define DISPLAY_UART_RX_GPIO GPIO_NUM_17
#define DISPLAY_UART_TX_GPIO GPIO_NUM_18
#define EXTERNAL_UART_BAUD_RATE 115200

#define OPENMV_LINE_MAX_LENGTH 32
#define DISPLAY_LINE_MAX_LENGTH 128
#define DISPLAY_COMMAND_PREFIX "-prints:"

static const char *TAG = "EXT_COMMS";
static openmv_color_callback_t s_color_callback;
static display_task_callback_t s_task_callback;
static bool s_display_signal_detected;

static bool parse_openmv_command(const char *command, openmv_color_t *color)
{
    if (strcmp(command, "RED") == 0) {
        *color = OPENMV_COLOR_RED;
    } else if (strcmp(command, "GREEN") == 0) {
        *color = OPENMV_COLOR_GREEN;
    } else if (strcmp(command, "BLUE") == 0) {
        *color = OPENMV_COLOR_BLUE;
    } else if (strcmp(command, "GRAY") == 0) {
        *color = OPENMV_COLOR_GRAY;
    } else if (strcmp(command, "GREY") == 0) {
        *color = OPENMV_COLOR_GRAY;
    } else if (strcmp(command, "UNKNOW") == 0) {
        *color = OPENMV_COLOR_UNKNOWN;
    } else if (strcmp(command, "OK") == 0) {
        *color = OPENMV_COMMAND_OK;
    } else {
        return false;
    }
    return true;
}

static void openmv_uart_task(void *arg)
{
    (void)arg;
    char line[OPENMV_LINE_MAX_LENGTH];
    size_t line_length = 0;
    uint8_t byte = 0;

    while (true) {
        if (uart_read_bytes(OPENMV_UART_NUM, &byte, 1, pdMS_TO_TICKS(100)) != 1) {
            continue;
        }

        if (byte == '\r' || byte == '\n') {
            if (line_length == 0) {
                continue;
            }
            line[line_length] = '\0';
            openmv_color_t color;
            if (parse_openmv_command(line, &color)) {
                if (s_color_callback != NULL) {
                    s_color_callback(color);
                }
            }
            line_length = 0;
        } else if (line_length < sizeof(line) - 1) {
            line[line_length++] = (char)byte;
        } else {
            line_length = 0;
        }
    }
}

static bool parse_display_selection(const char *line, uint8_t *position,
                                    openmv_color_t *color)
{
    unsigned int position_value = 0;
    char color_text[16] = {0};
    int consumed = 0;
    if (sscanf(line, "%u,%15[^\r\n ]%n", &position_value, color_text, &consumed) != 2 ||
        line[consumed] != '\0' || position_value < 1 || position_value > 4) {
        return false;
    }
    for (size_t i = 0; color_text[i] != '\0'; ++i) {
        color_text[i] = (char)toupper((unsigned char)color_text[i]);
    }
    if (!parse_openmv_command(color_text, color) || *color == OPENMV_COLOR_UNKNOWN) {
        return false;
    }
    *position = (uint8_t)position_value;
    return true;
}

static void process_display_frame(const char *line, display_task_t *pending_task)
{
    const size_t prefix_length = strlen(DISPLAY_COMMAND_PREFIX);
    if (strncmp(line, DISPLAY_COMMAND_PREFIX, prefix_length) != 0) {
        ESP_LOGW(TAG, "Ignored display command: %s", line);
    } else if (strcmp(line + prefix_length, "$") == 0) {
        ESP_LOGI(TAG, "Display task complete");
        if (s_task_callback != NULL) {
            s_task_callback(pending_task);
        }
        *pending_task = (display_task_t){
            .position_color = {OPENMV_COLOR_UNKNOWN, OPENMV_COLOR_UNKNOWN,
                               OPENMV_COLOR_UNKNOWN, OPENMV_COLOR_UNKNOWN},
        };
    } else {
        uint8_t position;
        openmv_color_t color;
        const char *selection = line + prefix_length;
        if (parse_display_selection(selection, &position, &color)) {
            pending_task->position_color[position - 1] = color;
            ESP_LOGI(TAG, "Display selection: position=%u color=%s", position, selection);
        } else {
            ESP_LOGW(TAG, "Ignored display command: %s", line);
        }
    }
}

static bool is_grey_frame_without_semicolon(const char *line)
{
    const size_t prefix_length = strlen(DISPLAY_COMMAND_PREFIX);
    if (strncmp(line, DISPLAY_COMMAND_PREFIX, prefix_length) != 0) {
        return false;
    }
    const char *last_comma = strrchr(line + prefix_length, ',');
    return last_comma != NULL && strcmp(last_comma + 1, "grey") == 0;
}

static void display_uart_task(void *arg)
{
    (void)arg;
    char line[DISPLAY_LINE_MAX_LENGTH];
    size_t line_length = 0;
    uint8_t byte = 0;
    display_task_t pending_task = {
        .position_color = {OPENMV_COLOR_UNKNOWN, OPENMV_COLOR_UNKNOWN,
                           OPENMV_COLOR_UNKNOWN, OPENMV_COLOR_UNKNOWN},
    };

    while (true) {
        if (uart_read_bytes(DISPLAY_UART_NUM, &byte, 1, pdMS_TO_TICKS(100)) != 1) {
            continue;
        }
        if (!s_display_signal_detected) {
            s_display_signal_detected = true;
            ESP_LOGI(TAG, "Serial display signal detected");
        }
        if (byte == ';') {
            line[line_length] = '\0';
            process_display_frame(line, &pending_task);
            line_length = 0;
        } else if (byte == '\r' || byte == '\n') {
            if (line_length > 0) {
                line[line_length] = '\0';
                if (is_grey_frame_without_semicolon(line)) {
                    process_display_frame(line, &pending_task);
                    line_length = 0;
                }
            }
            /* Other commands are executed only after their terminating ';'. */
            continue;
        } else if (line_length < sizeof(line) - 1) {
            line[line_length++] = (char)byte;
        } else {
            ESP_LOGW(TAG, "Display command too long; discarded");
            line_length = 0;
        }
    }
}

static esp_err_t configure_uart(uart_port_t uart_num, int tx_gpio, int rx_gpio)
{
    const uart_config_t config = {
        .baud_rate = EXTERNAL_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(uart_num, 256, 0, 0, NULL, 0), TAG,
                        "install UART driver");
    ESP_RETURN_ON_ERROR(uart_param_config(uart_num, &config), TAG, "configure UART");
    return uart_set_pin(uart_num, tx_gpio, rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

esp_err_t external_comms_init(openmv_color_callback_t color_callback,
                              display_task_callback_t task_callback)
{
    s_color_callback = color_callback;
    s_task_callback = task_callback;
    ESP_RETURN_ON_ERROR(configure_uart(OPENMV_UART_NUM, OPENMV_UART_TX_GPIO,
                                       OPENMV_UART_RX_GPIO), TAG, "configure OpenMV UART");
    ESP_RETURN_ON_ERROR(configure_uart(DISPLAY_UART_NUM, DISPLAY_UART_TX_GPIO,
                                       DISPLAY_UART_RX_GPIO), TAG, "configure display UART");
    if (xTaskCreate(openmv_uart_task, "openmv_uart", 3072, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(display_uart_task, "display_uart", 3072, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t display_send_color_counts(uint8_t position, uint32_t red, uint32_t blue,
                                    uint32_t green, uint32_t gray)
{
    if (position < 1 || position > 4) {
        return ESP_ERR_INVALID_ARG;
    }

    char message[128];
    const int length = snprintf(message, sizeof(message),
                                "Position:%u Red:%lu Blue:%lu Green:%lu Gray:%lu\r\n",
                                position, (unsigned long)red, (unsigned long)blue,
                                (unsigned long)green, (unsigned long)gray);
    if (length < 0 || length >= (int)sizeof(message)) {
        return ESP_FAIL;
    }
    return uart_write_bytes(DISPLAY_UART_NUM, message, length) == length ? ESP_OK : ESP_FAIL;
}

esp_err_t display_send_text(const char *text)
{
    if (text == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const size_t length = strlen(text);
    return uart_write_bytes(DISPLAY_UART_NUM, text, length) == (int)length ? ESP_OK : ESP_FAIL;
}
