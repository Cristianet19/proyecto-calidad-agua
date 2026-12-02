#include "ili9341.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define FILL_BUF_PIXELS 3200   // 10 lines of 320 pixels (6400 bytes)

static const char *TAG = "ili9341";

static spi_device_handle_t s_spi;
static uint16_t *s_buf;   // DMA-capable buffer used to send pixels

typedef struct {
    uint8_t cmd;
    uint8_t len;        // number of parameter bytes
    uint8_t delay_ms;   // wait after the command
    uint8_t data[15];
} init_cmd_t;

// Standard ILI9341 power-up sequence
static const init_cmd_t INIT_CMDS[] = {
    {0x01, 0, 150, {0}},                                     // Software reset
    {0xEF, 3, 0, {0x03, 0x80, 0x02}},
    {0xCF, 3, 0, {0x00, 0xC1, 0x30}},
    {0xED, 4, 0, {0x64, 0x03, 0x12, 0x81}},
    {0xE8, 3, 0, {0x85, 0x00, 0x78}},
    {0xCB, 5, 0, {0x39, 0x2C, 0x00, 0x34, 0x02}},
    {0xF7, 1, 0, {0x20}},
    {0xEA, 2, 0, {0x00, 0x00}},
    {0xC0, 1, 0, {0x23}},                                    // Power control 1
    {0xC1, 1, 0, {0x10}},                                    // Power control 2
    {0xC5, 2, 0, {0x3E, 0x28}},                              // VCOM control 1
    {0xC7, 1, 0, {0x86}},                                    // VCOM control 2
    {0x36, 1, 0, {ILI9341_MADCTL}},                          // Memory access control (orientation)
    {0x37, 1, 0, {0x00}},                                    // Vertical scroll start
    {0x3A, 1, 0, {0x55}},                                    // Pixel format: 16 bits per pixel
    {0xB1, 2, 0, {0x00, 0x18}},                              // Frame rate
    {0xB6, 3, 0, {0x08, 0x82, 0x27}},                        // Display function control
    {0xF2, 1, 0, {0x00}},                                    // 3-gamma off
    {0x26, 1, 0, {0x01}},                                    // Gamma curve
    {0xE0, 15, 0, {0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
                   0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00}},   // Positive gamma
    {0xE1, 15, 0, {0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
                   0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F}},   // Negative gamma
    {0x11, 0, 120, {0}},                                     // Sleep out
    {0x29, 0, 20, {0}},                                      // Display on
};

// Called right before each SPI transfer: sets the D/C line (0 = command, 1 = data)
static void pre_transfer_cb(spi_transaction_t *t)
{
    gpio_set_level(ILI9341_PIN_DC, (int)(intptr_t)t->user);
}

static esp_err_t send_cmd(uint8_t cmd)
{
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = &cmd,
        .user = (void *)0,
    };
    return spi_device_polling_transmit(s_spi, &t);
}

static esp_err_t send_data(const void *data, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = data,
        .user = (void *)1,
    };
    return spi_device_polling_transmit(s_spi, &t);
}

// Sends a command with up to 15 parameter bytes. The parameters are copied to the
// stack first because constant tables live in flash, which DMA cannot read.
static esp_err_t send_cmd_with_data(uint8_t cmd, const uint8_t *data, size_t len)
{
    uint8_t tmp[16];
    esp_err_t err = send_cmd(cmd);
    if (err != ESP_OK || len == 0) {
        return err;
    }
    memcpy(tmp, data, len);
    return send_data(tmp, len);
}

static esp_err_t set_window(int x0, int y0, int x1, int y1)
{
    uint8_t col[4] = {(uint8_t)(x0 >> 8), (uint8_t)(x0 & 0xFF), (uint8_t)(x1 >> 8), (uint8_t)(x1 & 0xFF)};
    uint8_t row[4] = {(uint8_t)(y0 >> 8), (uint8_t)(y0 & 0xFF), (uint8_t)(y1 >> 8), (uint8_t)(y1 & 0xFF)};

    ESP_RETURN_ON_ERROR(send_cmd_with_data(0x2A, col, 4), TAG, "column address failed");
    ESP_RETURN_ON_ERROR(send_cmd_with_data(0x2B, row, 4), TAG, "row address failed");
    return send_cmd(0x2C);   // Memory write: the following data are pixels
}

esp_err_t ili9341_init(void)
{
    // D/C and RESET are plain outputs
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << ILI9341_PIN_DC) | (1ULL << ILI9341_PIN_RST),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio_config failed");

    spi_bus_config_t bus = {
        .mosi_io_num = ILI9341_PIN_MOSI,
        .miso_io_num = ILI9341_PIN_MISO,
        .sclk_io_num = ILI9341_PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FILL_BUF_PIXELS * 2,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(ILI9341_SPI_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi_bus_initialize failed");

    spi_device_interface_config_t dev = {
        .clock_speed_hz = ILI9341_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = ILI9341_PIN_CS,
        .queue_size = 7,
        .pre_cb = pre_transfer_cb,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(ILI9341_SPI_HOST, &dev, &s_spi), TAG, "spi_bus_add_device failed");

    s_buf = heap_caps_malloc(FILL_BUF_PIXELS * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (s_buf == NULL) {
        ESP_LOGE(TAG, "Could not allocate the DMA buffer");
        return ESP_ERR_NO_MEM;
    }

    // Hardware reset
    gpio_set_level(ILI9341_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(ILI9341_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    for (size_t i = 0; i < sizeof(INIT_CMDS) / sizeof(INIT_CMDS[0]); i++) {
        const init_cmd_t *c = &INIT_CMDS[i];
        ESP_RETURN_ON_ERROR(send_cmd_with_data(c->cmd, c->data, c->len), TAG, "init command 0x%02X failed", c->cmd);
        if (c->delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
        }
    }

    ESP_LOGI(TAG, "ILI9341 initialized (%dx%d)", ILI9341_WIDTH, ILI9341_HEIGHT);
    return ESP_OK;
}

void ili9341_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    // Clip to the screen
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > ILI9341_WIDTH)  { w = ILI9341_WIDTH - x; }
    if (y + h > ILI9341_HEIGHT) { h = ILI9341_HEIGHT - y; }
    if (w <= 0 || h <= 0) {
        return;
    }

    size_t total = (size_t)w * (size_t)h;
    size_t chunk = (total < FILL_BUF_PIXELS) ? total : FILL_BUF_PIXELS;

    // The panel expects the high byte first
    uint16_t be = (uint16_t)((color >> 8) | (color << 8));
    for (size_t i = 0; i < chunk; i++) {
        s_buf[i] = be;
    }

    if (set_window(x, y, x + w - 1, y + h - 1) != ESP_OK) {
        ESP_LOGE(TAG, "set_window failed");
        return;
    }
    while (total > 0) {
        size_t n = (total < FILL_BUF_PIXELS) ? total : FILL_BUF_PIXELS;
        if (send_data(s_buf, n * sizeof(uint16_t)) != ESP_OK) {
            ESP_LOGE(TAG, "pixel transfer failed");
            return;
        }
        total -= n;
    }
}

void ili9341_fill_screen(uint16_t color)
{
    ili9341_fill_rect(0, 0, ILI9341_WIDTH, ILI9341_HEIGHT, color);
}

void ili9341_draw_bitmap(int x, int y, int w, int h, const uint16_t *pixels)
{
    if (x < 0 || y < 0 || w <= 0 || h <= 0 || x + w > ILI9341_WIDTH || y + h > ILI9341_HEIGHT) {
        ESP_LOGW(TAG, "draw_bitmap: rectangle outside the screen");
        return;
    }
    if (set_window(x, y, x + w - 1, y + h - 1) != ESP_OK) {
        ESP_LOGE(TAG, "set_window failed");
        return;
    }

    size_t total = (size_t)w * (size_t)h;
    size_t done = 0;
    while (done < total) {
        size_t n = total - done;
        if (n > FILL_BUF_PIXELS) {
            n = FILL_BUF_PIXELS;
        }
        // The panel expects the high byte first
        for (size_t i = 0; i < n; i++) {
            uint16_t p = pixels[done + i];
            s_buf[i] = (uint16_t)((p >> 8) | (p << 8));
        }
        if (send_data(s_buf, n * sizeof(uint16_t)) != ESP_OK) {
            ESP_LOGE(TAG, "pixel transfer failed");
            return;
        }
        done += n;
    }
}