#include "tft_display.h"

#include <math.h>
#include <stdbool.h>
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

#define ARRAY_LEN(a)      ((int)(sizeof(a) / sizeof((a)[0])))
#define PI_F              3.14159265f

// ---- Layout: a 2x2 grid on the 320x240 screen, one gauge per cell ----
#define GRID_COLS   2
#define GRID_ROWS   2
#define CELL_MARGIN 2
#define CELL_W      (ILI9341_WIDTH / GRID_COLS - 2 * CELL_MARGIN)    // 156 px
#define CELL_H      (ILI9341_HEIGHT / GRID_ROWS - 2 * CELL_MARGIN)   // 116 px

// A cell is drawn in horizontal bands, so only a small RAM buffer is needed (156 x 29 px, about 9 KB)
#define BAND_H      29
_Static_assert(CELL_H % BAND_H == 0, "BAND_H must divide CELL_H");

// ---- Gauge geometry (pixels, relative to the top-left corner of the cell) ----
#define GAUGE_CX    (CELL_W / 2)
#define GAUGE_CY    80
#define R_OUT       58      // outer radius of the colored arc
#define R_IN        44      // inner radius of the colored arc
#define R_NEEDLE    50
#define R_HUB       5
#define NEEDLE_HALF_WIDTH 1.5f
#define TITLE_Y     4
#define MINMAX_Y    (GAUGE_CY + 5)
#define MINMAX_DX   ((R_OUT + R_IN) / 2)
#define VALUE_Y     92
#define BORDER_W    2

#define GLYPH_H     7       // Height of the 5x7 font, in pixels

// ---- Colors (RGB565) ----
#define COLOR_BG       ILI9341_RGB565(22, 26, 34)
#define COLOR_BORDER   ILI9341_RGB565(60, 68, 84)
#define COLOR_TITLE    ILI9341_RGB565(210, 215, 225)
#define COLOR_DIM      ILI9341_RGB565(150, 160, 175)
#define COLOR_GREEN    ILI9341_RGB565(0, 170, 70)
#define COLOR_AMBER    ILI9341_RGB565(255, 190, 0)
#define COLOR_RED      ILI9341_RGB565(220, 50, 50)
#define COLOR_BLUE     ILI9341_RGB565(60, 140, 220)
#define COLOR_NEEDLE   ILI9341_WHITE

enum {
    CELL_TDS = 0,
    CELL_PH,
    CELL_TURBIDITY,
    CELL_TEMPERATURE,
    CELL_COUNT,
};

// A zone of the gauge: from the end of the previous zone up to "upto" (exclusive)
typedef struct {
    float upto;
    uint16_t color;
} zone_t;

typedef struct {
    const char *title;      // Name shown above the gauge
    const char *min_text;   // Label under the left end of the arc
    const char *max_text;   // Label under the right end of the arc
    int decimals;           // Decimals of the value shown
    float min;
    float max;
    const zone_t *zones;
    int zone_count;
} gauge_t;

// The zones match the thresholds of classify() in main.c (keep them in sync if you change them):
//   TDS: doubtful from 300 ppm, contaminated from 600 ppm
//   pH: clean 6.5 - 8.5, doubtful 6.0 - 6.5 and 8.5 - 9.0, contaminated outside
//   Turbidity: doubtful from 1, contaminated from 4 (the scale ends at 10: adjust it after calibrating)
//   Temperature: no judgement (neutral blue)
static const zone_t TDS_ZONES[]  = {{300, COLOR_GREEN}, {600, COLOR_AMBER}, {1000, COLOR_RED}};
static const zone_t PH_ZONES[]   = {{6.0f, COLOR_RED}, {6.5f, COLOR_AMBER}, {8.5f, COLOR_GREEN},
                                    {9.0f, COLOR_AMBER}, {14.0f, COLOR_RED}};
static const zone_t TURB_ZONES[] = {{1.0f, COLOR_GREEN}, {4.0f, COLOR_AMBER}, {10.0f, COLOR_RED}};
static const zone_t TEMP_ZONES[] = {{50.0f, COLOR_BLUE}};

static const gauge_t GAUGES[CELL_COUNT] = {
    [CELL_TDS]         = {"TDS PPM",   "0", "1000", 0, 0.0f, 1000.0f, TDS_ZONES,  ARRAY_LEN(TDS_ZONES)},
    [CELL_PH]          = {"PH",        "0", "14",   1, 0.0f, 14.0f,   PH_ZONES,   ARRAY_LEN(PH_ZONES)},
    [CELL_TURBIDITY]   = {"TURBIDITY", "0", "10",   1, 0.0f, 10.0f,   TURB_ZONES, ARRAY_LEN(TURB_ZONES)},
    [CELL_TEMPERATURE] = {"TEMP C",    "0", "50",   1, 0.0f, 50.0f,   TEMP_ZONES, ARRAY_LEN(TEMP_ZONES)},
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

static const char *TAG = "tft_display";

static QueueHandle_t s_queue;                 // Length 1: it always holds only the newest readings
static uint16_t s_band[CELL_W * BAND_H];      // The band of the cell being drawn
static int s_band_y0;                         // First row (inside the cell) of the current band

// ---- Drawing primitives. All coordinates are relative to the cell; pixels outside the band are skipped ----

static void put(int x, int y, uint16_t color)
{
    int ry = y - s_band_y0;
    if (x < 0 || x >= CELL_W || ry < 0 || ry >= BAND_H) {
        return;
    }
    s_band[ry * CELL_W + x] = color;
}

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

static void draw_text(int x, int y, const char *text, int scale, uint16_t color)
{
    if (y + GLYPH_H * scale <= s_band_y0 || y >= s_band_y0 + BAND_H) {
        return;   // The text is entirely outside this band
    }
    for (; *text != '\0'; text++) {
        const uint8_t *glyph = FONT5X7[glyph_index(*text)];
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < GLYPH_H; row++) {
                if (!(glyph[col] & (1 << row))) {
                    continue;
                }
                for (int dy = 0; dy < scale; dy++) {
                    for (int dx = 0; dx < scale; dx++) {
                        put(x + col * scale + dx, y + row * scale + dy, color);
                    }
                }
            }
        }
        x += 6 * scale;   // 5 columns + 1 column of spacing
    }
}

static void draw_text_centered(int cx, int y, const char *text, int scale, uint16_t color)
{
    int width = (int)strlen(text) * 6 * scale - scale;
    draw_text(cx - width / 2, y, text, scale, color);
}

static void draw_border(uint16_t color)
{
    for (int t = 0; t < BORDER_W; t++) {
        for (int x = 0; x < CELL_W; x++) {
            put(x, t, color);
            put(x, CELL_H - 1 - t, color);
        }
        for (int y = s_band_y0; y < s_band_y0 + BAND_H; y++) {
            put(t, y, color);
            put(CELL_W - 1 - t, y, color);
        }
    }
}

// Color of the zone that contains the value (values out of range use the first or last zone)
static uint16_t zone_color(const gauge_t *g, float v)
{
    for (int i = 0; i < g->zone_count; i++) {
        if (v < g->zones[i].upto) {
            return g->zones[i].color;
        }
    }
    return g->zones[g->zone_count - 1].color;
}

// Half ring (upper semicircle) split in colored zones: minimum on the left, maximum on the right
static void draw_arc(const gauge_t *g)
{
    int y_start = GAUGE_CY - R_OUT;
    int y_end = GAUGE_CY;
    if (y_start < s_band_y0) y_start = s_band_y0;
    if (y_end > s_band_y0 + BAND_H - 1) y_end = s_band_y0 + BAND_H - 1;

    for (int y = y_start; y <= y_end; y++) {
        int dy = GAUGE_CY - y;   // >= 0: above the center
        for (int x = GAUGE_CX - R_OUT; x <= GAUGE_CX + R_OUT; x++) {
            int dx = x - GAUGE_CX;
            int r2 = dx * dx + dy * dy;
            if (r2 < R_IN * R_IN || r2 > R_OUT * R_OUT) {
                continue;
            }
            float angle = atan2f((float)dy, (float)dx);       // 0 (right) .. PI (left)
            float frac = 1.0f - angle / PI_F;                  // 0 (left) .. 1 (right)
            put(x, y, zone_color(g, g->min + frac * (g->max - g->min)));
        }
    }
}

static void draw_needle(float frac)
{
    float angle = PI_F * (1.0f - frac);
    float vx = R_NEEDLE * cosf(angle);
    float vy = -R_NEEDLE * sinf(angle);   // Screen Y grows downwards
    float len2 = vx * vx + vy * vy;

    int x_min = GAUGE_CX + (int)floorf(fminf(0.0f, vx)) - 2;
    int x_max = GAUGE_CX + (int)ceilf(fmaxf(0.0f, vx)) + 2;
    int y_min = GAUGE_CY + (int)floorf(fminf(0.0f, vy)) - 2;
    int y_max = GAUGE_CY + (int)ceilf(fmaxf(0.0f, vy)) + 2;
    if (y_min < s_band_y0) y_min = s_band_y0;
    if (y_max > s_band_y0 + BAND_H - 1) y_max = s_band_y0 + BAND_H - 1;

    for (int y = y_min; y <= y_max; y++) {
        for (int x = x_min; x <= x_max; x++) {
            float wx = (float)(x - GAUGE_CX);
            float wy = (float)(y - GAUGE_CY);
            float t = (wx * vx + wy * vy) / len2;   // Position of the closest point of the segment
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            float ex = wx - t * vx;
            float ey = wy - t * vy;
            if (ex * ex + ey * ey <= NEEDLE_HALF_WIDTH * NEEDLE_HALF_WIDTH) {
                put(x, y, COLOR_NEEDLE);
            }
        }
    }
}

// Round hub at the base of the needle
static void draw_hub(void)
{
    int y_min = GAUGE_CY - R_HUB;
    int y_max = GAUGE_CY + R_HUB;
    if (y_min < s_band_y0) y_min = s_band_y0;
    if (y_max > s_band_y0 + BAND_H - 1) y_max = s_band_y0 + BAND_H - 1;

    for (int y = y_min; y <= y_max; y++) {
        for (int x = GAUGE_CX - R_HUB; x <= GAUGE_CX + R_HUB; x++) {
            int dx = x - GAUGE_CX;
            int dy = y - GAUGE_CY;
            int r2 = dx * dx + dy * dy;
            if (r2 <= 4) {
                put(x, y, COLOR_BG);
            } else if (r2 <= R_HUB * R_HUB) {
                put(x, y, COLOR_NEEDLE);
            }
        }
    }
}

// Draws one whole gauge cell, band by band, and sends it to the screen
static void render_cell(int index, bool has_value, float value)
{
    const gauge_t *g = &GAUGES[index];

    char text[16] = "--";
    uint16_t value_color = COLOR_DIM;
    uint16_t border_color = COLOR_BORDER;
    float frac = 0.0f;
    if (has_value) {
        snprintf(text, sizeof(text), "%.*f", g->decimals, value);
        value_color = zone_color(g, value);
        border_color = value_color;   // The border shows the state of this magnitude at a glance
        frac = (value - g->min) / (g->max - g->min);
        if (frac < 0.0f) frac = 0.0f;
        if (frac > 1.0f) frac = 1.0f;
    }

    int x0 = (index % GRID_COLS) * (ILI9341_WIDTH / GRID_COLS) + CELL_MARGIN;
    int y0 = (index / GRID_COLS) * (ILI9341_HEIGHT / GRID_ROWS) + CELL_MARGIN;

    for (int band = 0; band < CELL_H / BAND_H; band++) {
        s_band_y0 = band * BAND_H;
        for (int i = 0; i < CELL_W * BAND_H; i++) {
            s_band[i] = COLOR_BG;
        }

        draw_border(border_color);
        draw_text_centered(GAUGE_CX, TITLE_Y, g->title, 2, COLOR_TITLE);
        draw_arc(g);
        draw_text_centered(GAUGE_CX - MINMAX_DX, MINMAX_Y, g->min_text, 1, COLOR_DIM);
        draw_text_centered(GAUGE_CX + MINMAX_DX, MINMAX_Y, g->max_text, 1, COLOR_DIM);
        if (has_value) {
            draw_needle(frac);
        }
        draw_hub();
        draw_text_centered(GAUGE_CX, VALUE_Y, text, 3, value_color);

        ili9341_draw_bitmap(x0, y0 + s_band_y0, CELL_W, BAND_H, s_band);
    }
}

static void draw_all(const tft_readings_t *r)
{
    render_cell(CELL_TDS,         isfinite(r->tds),         r->tds);
    render_cell(CELL_PH,          isfinite(r->ph),          r->ph);
    render_cell(CELL_TURBIDITY,   isfinite(r->turbidity),   r->turbidity);
    render_cell(CELL_TEMPERATURE, isfinite(r->temperature), r->temperature);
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

    // Empty gauges until the first readings arrive
    for (int i = 0; i < CELL_COUNT; i++) {
        render_cell(i, false, 0.0f);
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