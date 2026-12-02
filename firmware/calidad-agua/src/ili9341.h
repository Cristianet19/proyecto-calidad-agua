#pragma once

#include <stdint.h>
#include "esp_err.h"

// ---- Wiring (ESP32 GPIO numbers) ----
#define ILI9341_SPI_HOST     SPI2_HOST
#define ILI9341_PIN_SCK      14
#define ILI9341_PIN_MOSI     27
#define ILI9341_PIN_MISO     (-1)   // Not connected yet (the touch controller will need GPIO 34)
#define ILI9341_PIN_CS       26
#define ILI9341_PIN_DC       25
#define ILI9341_PIN_RST      16
// The backlight (LED pin of the module) is wired directly to 3V3

#define ILI9341_SPI_CLOCK_HZ (20 * 1000 * 1000)

// ---- Orientation: landscape, 320 x 240 ----
// MADCTL register: 0x28 = landscape, BGR color order.
// If the image is rotated 180 degrees use 0xE8. If red and blue are swapped, clear the BGR bit (0x20).
#define ILI9341_MADCTL       0xE8
#define ILI9341_WIDTH        320
#define ILI9341_HEIGHT       240

// ---- RGB565 colors ----
#define ILI9341_RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
#define ILI9341_BLACK        0x0000
#define ILI9341_WHITE        0xFFFF
#define ILI9341_RED          0xF800
#define ILI9341_GREEN        0x07E0
#define ILI9341_BLUE         0x001F
#define ILI9341_YELLOW       0xFFE0

// Initializes the SPI bus, resets the panel and turns the display on.
esp_err_t ili9341_init(void);

// Fills a rectangle with one color (clipped to the screen).
void ili9341_fill_rect(int x, int y, int w, int h, uint16_t color);

// Fills the whole screen with one color.
void ili9341_fill_screen(uint16_t color);

// Draws an image (RGB565, row by row) at the given position. It must fit inside the screen.
void ili9341_draw_bitmap(int x, int y, int w, int h, const uint16_t *pixels);