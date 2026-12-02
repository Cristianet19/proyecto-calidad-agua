#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#define SSD1306_WIDTH  128
#define SSD1306_HEIGHT 32
#define SSD1306_FB_SIZE (SSD1306_WIDTH * SSD1306_HEIGHT / 8)

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t fb[SSD1306_FB_SIZE];       // Frame buffer (1 bit per pixel)
    uint8_t tx[1 + SSD1306_FB_SIZE];   // I2C transfer buffer (control byte + data)
} ssd1306_t;

// Adds the display to an existing I2C bus and runs the init sequence.
esp_err_t ssd1306_init(ssd1306_t *oled, i2c_master_bus_handle_t bus, uint8_t addr);

// Clears the frame buffer (nothing is sent until ssd1306_flush()).
void ssd1306_clear(ssd1306_t *oled);

// Draws text into the frame buffer. Uppercase letters, digits, space and "!-.:" only.
// scale = 1 gives 6x8 px per character, scale = 2 gives 12x16 px, and so on.
void ssd1306_draw_text(ssd1306_t *oled, int x, int y, const char *text, int scale);

// Sends the frame buffer to the display.
esp_err_t ssd1306_flush(ssd1306_t *oled);

// Width in pixels that the text will take at the given scale.
int ssd1306_text_width(const char *text, int scale);

// Inverts the whole panel (dark text on a lit background) without redrawing.
esp_err_t ssd1306_set_inverted(ssd1306_t *oled, bool inverted);