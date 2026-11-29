#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/* I2C pin assignment for SSD1306 OLED */
#define OLED_I2C_SCL_GPIO GPIO_NUM_40
#define OLED_I2C_SDA_GPIO GPIO_NUM_41
#define OLED_I2C_ADDR     0x3C

/* Display dimensions */
#define OLED_WIDTH  128
#define OLED_HEIGHT 64

/**
 * @brief Initialize the I2C bus and SSD1306 OLED display.
 *
 * Call once during app_main, before any other oled_* functions.
 *
 * @return ESP_OK on success, otherwise an error code.
 */
esp_err_t oled_init(void);

/** @brief Return the I2C address detected during oled_init(), or 0 if absent. */
uint8_t oled_get_address(void);

/**
 * @brief Clear the entire display buffer and update the screen.
 */
void oled_clear(void);

/**
 * @brief Set the cursor position for text output.
 *
 * @param page  Character row (0–7 for 8px font, 0–3 for 16px font).
 * @param col   Pixel column (0–127).
 */
void oled_set_cursor(uint8_t page, uint8_t col);

/**
 * @brief Write a single character at the current cursor position (8x16 font).
 *
 * Cursor advances by 8 pixels automatically. Wraps to the next page if
 * the character would cross the right edge.
 *
 * @param c  ASCII character to draw.
 */
void oled_putc(char c);

/**
 * @brief Write a NUL-terminated string starting at the current cursor.
 *
 * @param str  ASCII string to draw.
 */
void oled_puts(const char *str);

/**
 * @brief Print formatted text at (page, col) — lightweight printf wrapper.
 *
 * The format buffer is limited to 64 characters; excess is truncated.
 *
 * @param page  Character row (0–7).
 * @param col   Pixel column (0–127).
 * @param fmt   printf-style format string.
 * @param ...   Format arguments.
 */
void oled_printf(uint8_t page, uint8_t col, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/**
 * @brief Refresh the entire GDDRAM from the local frame-buffer.
 *
 * Called automatically by oled_clear / oled_putc / oled_puts / oled_printf.
 * No need to call explicitly unless you manipulate the buffer directly.
 */
void oled_flush(void);

/**
 * @brief Draw a filled horizontal bar (e.g. progress / status indicator).
 *
 * @param page   Character row (0–7).
 * @param col    Start pixel column (0–127).
 * @param width  Bar width in pixels (clamped to remaining row width).
 * @param on     true = fill, false = clear.
 */
void oled_fill_bar(uint8_t page, uint8_t col, uint8_t width, bool on);

/**
 * @brief Replace the screen with four 16-character status lines.
 *
 * Each line uses the 8x16 font and is clipped to 16 ASCII characters.  The
 * frame-buffer is flushed only once, making this suitable for live status
 * monitoring without issuing one full I2C refresh per character.
 */
void oled_show_status(const char *line0, const char *line1,
                      const char *line2, const char *line3);
