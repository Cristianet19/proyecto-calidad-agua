#include "tft_display.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "ili9341.h"

#define TFT_TASK_STACK    4096
#define TFT_TASK_PRIORITY 2

// Layout: a 2x2 grid on the 320x240 screen, one box per magnitude
#define GRID_COLS   2
#define GRID_ROWS   2
#define CELL_MARGIN 2
#define CELL_W      (ILI9341_WIDTH / GRID_COLS - 2 * CELL_MARGIN)    // 156 px
#define CELL_H      (ILI9341_HEIGHT / GRID_ROWS - 2 * CELL_MARGIN)   // 116 px

// Text lines inside a box (y offset from the top of the box)
#define LABEL_SCALE 2
#define LABEL_Y     10
#define VALUE_SCALE 4
#define VALUE_Y     40
#define LEVEL_SCALE 2
#define LEVEL_Y     88

#define GLYPH_HEIGHT 7   // Height of the 5x7 font, in pixels

// A text line is drawn into this buffer and sent to the screen in one go.
// It is sized for the tallest line (the value).
#define LINE_BUF_PIXELS (CELL_W * GLYPH_HEIGHT * VALUE_SCALE)

enum {
    CELL_TDS = 0,
    CELL_PH,
    CELL_TURBIDITY,
    CELL_TEMPERATURE,
    CELL_COUNT,
};

typedef struct {
    uint16_t bg;
    uint16_t fg;
    const char *text;   // Short text shown at the bottom of the box
} level_style_t;

static const char *TAG = "tft_display";

static const char *const LABELS[CELL_COUNT] = {
    [CELL_TDS]         = "TDS PPM",
    [CELL_PH]          = "PH",
    [CELL_TURBIDITY]   = "TURBIDITY",
    [CELL_TEMPERATURE] = "TEMP C",
};

static const level_style_t LEVEL_STYLE[] = {
    [TFT_LEVEL_NONE]    = {ILI9341_RGB565(40, 60, 100), ILI9341_WHITE, ""},
    [TFT_LEVEL_OK]      = {ILI9341_RGB565(0, 130, 50),  ILI9341_WHITE, "OK"},
    [TFT_LEVEL_WARNING] = {ILI9341_RGB565(255, 190, 0), ILI9341_BLACK, "WARNING"},
    [TFT_LEVEL_BAD]     = {ILI9341_RGB565(200, 30, 30), ILI9341_WHITE, "ALERT"},
};

// 5x7 font, one byte per column (bit 0 = top row).
// Order: ' ' '!' '-' '.' ':' '0'..'9' 'A'..'Z'
static const uint8_t FONT5X7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
};

static QueueHandle_t s_queue;                 // Length 1: it always holds only the newest readings
static uint16_t s_line[LINE_BUF_PIXELS];      // Pixels of the text line being drawn
static uint8_t s_last_level[CELL_COUNT];      // Level each box was last painted with

static int glyph_index(char c)
{
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    if (c == '!') return 1;
    if (c == '-') return 2;
    if (c == '.') return 3;
    if (c == ':') return 4;
    if (c >= '0' && c <= '9') return 5 + (c - '0');
    if (c >= 'A' && c <= 'Z') return 15 + (c - 'A');
    return 0;   // Unknown characters are drawn as a space
}

// Draws one centered line of text over a background of the box width and sends it to the screen.
// Since the whole line is repainted with its background, the previous text disappears.
static void draw_line(int box_x, int y, const char *text, int scale, uint16_t fg, uint16_t bg)
{
    if (scale > VALUE_SCALE) {
        scale = VALUE_SCALE;
    }
    const int w = CELL_W;
    const int h = GLYPH_HEIGHT * scale;

    for (int i = 0; i < w * h; i++) {
        s_line[i] = bg;
    }

    int len = (int)strlen(text);
    int text_w = (len > 0) ? len * 6 * scale - scale : 0;
    int x0 = (w - text_w) / 2;
    if (x0 < 0) {
        x0 = 0;
    }

    for (int n = 0; n < len; n++) {
        const uint8_t *glyph = FONT5X7[glyph_index(text[n])];
        int cx = x0 + n * 6 * scale;
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < GLYPH_HEIGHT; row++) {
                if (!(glyph[col] & (1 << row))) {
                    continue;
                }
                for (int dy = 0; dy < scale; dy++) {
                    for (int dx = 0; dx < scale; dx++) {
                        int px = cx + col * scale + dx;
                        int py = row * scale + dy;
                        if (px >= 0 && px < w) {
                            s_line[py * w + px] = fg;
                        }
                    }
                }
            }
        }
    }

    ili9341_draw_bitmap(box_x, y, w, h, s_line);
}

static void draw_cell(int index, const char *value, tft_level_t level)
{
    if ((int)level < 0 || (int)level > TFT_LEVEL_BAD) {
        level = TFT_LEVEL_NONE;
    }
    const level_style_t *style = &LEVEL_STYLE[level];

    int x = (index % GRID_COLS) * (ILI9341_WIDTH / GRID_COLS) + CELL_MARGIN;
    int y = (index / GRID_COLS) * (ILI9341_HEIGHT / GRID_ROWS) + CELL_MARGIN;

    // The box background is repainted only when its level (color) changes
    if (s_last_level[index] != (uint8_t)level) {
        ili9341_fill_rect(x, y, CELL_W, CELL_H, style->bg);
        s_last_level[index] = (uint8_t)level;
    }

    draw_line(x, y + LABEL_Y, LABELS[index], LABEL_SCALE, style->fg, style->bg);
    draw_line(x, y + VALUE_Y, value, VALUE_SCALE, style->fg, style->bg);
    draw_line(x, y + LEVEL_Y, style->text, LEVEL_SCALE, style->fg, style->bg);
}

static void draw_all(const tft_readings_t *r)
{
    char text[16];

    snprintf(text, sizeof(text), "%.0f", r->tds);
    draw_cell(CELL_TDS, text, r->tds_level);

    snprintf(text, sizeof(text), "%.1f", r->ph);
    draw_cell(CELL_PH, text, r->ph_level);

    snprintf(text, sizeof(text), "%.1f", r->turbidity);
    draw_cell(CELL_TURBIDITY, text, r->turbidity_level);

    snprintf(text, sizeof(text), "%.1f", r->temperature);
    draw_cell(CELL_TEMPERATURE, text, r->temperature_level);
}

static void tft_display_task(void *arg)
{
    (void)arg;
    tft_readings_t readings;

    while (true) {
        // Blocks until a new set of readings is posted (no CPU used while waiting)
        if (xQueueReceive(s_queue, &readings, portMAX_DELAY) == pdTRUE) {
            draw_all(&readings);
        }
    }
}

esp_err_t tft_display_init(void)
{
    esp_err_t err = ili9341_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ili9341_init failed: %s", esp_err_to_name(err));
        return err;
    }

    ili9341_fill_screen(ILI9341_BLACK);

    // Empty boxes until the first readings arrive
    memset(s_last_level, 0xFF, sizeof(s_last_level));
    for (int i = 0; i < CELL_COUNT; i++) {
        draw_cell(i, "--", TFT_LEVEL_NONE);
    }

    s_queue = xQueueCreate(1, sizeof(tft_readings_t));
    if (s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(tft_display_task, "tft_display", TFT_TASK_STACK, NULL,
                    TFT_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "TFT display started");
    return ESP_OK;
}

void tft_display_show_readings(const tft_readings_t *readings)
{
    if (s_queue == NULL || readings == NULL) {
        return;
    }
    // Never blocks: it replaces the readings that were waiting, if any
    xQueueOverwrite(s_queue, readings);
}