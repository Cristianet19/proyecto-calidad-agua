#include "display.h"

#include <stdbool.h>
#include <stdint.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "ssd1306.h"

#define DISPLAY_TASK_STACK    4096
#define DISPLAY_TASK_PRIORITY 2
#define DISPLAY_QUEUE_LEN     8
#define GLYPH_HEIGHT          7   // Height of the 5x7 font, in pixels
#define MAX_SCALE             3

enum {
    SCREEN_ML = 0,
    SCREEN_CAMERA,
    SCREEN_COUNT,
};

typedef struct {
    uint8_t screen;   // SCREEN_ML or SCREEN_CAMERA
    uint8_t value;    // display_ml_state_t or display_camera_state_t
} display_msg_t;

static const char *TAG = "display";

static const char *const ML_TEXT[] = {
    [DISPLAY_ML_CLEAN]        = "CLEAN",
    [DISPLAY_ML_DOUBTFUL]     = "DOUBTFUL",
    [DISPLAY_ML_CONTAMINATED] = "CONTAMINATED",
};

static const char *const CAMERA_TEXT[] = {
    [DISPLAY_CAM_CLEAN]        = "CLEAN",
    [DISPLAY_CAM_CONTAMINATED] = "CONTAMINATED",
    [DISPLAY_CAM_NONE]         = "NONE",
};

static const char *const SCREEN_NAME[SCREEN_COUNT] = {"Screen 1 (ML)", "Screen 2 (camera)"};

static ssd1306_t s_oled[SCREEN_COUNT];
static bool s_ready[SCREEN_COUNT];
static QueueHandle_t s_display_queue;

// Draws one centered line of text, as big as it fits on the screen.
static void draw_status(int screen, const char *text)
{
    ssd1306_t *oled = &s_oled[screen];

    int scale = MAX_SCALE;
    while (scale > 1 && ssd1306_text_width(text, scale) > SSD1306_WIDTH) {
        scale--;
    }
    int x = (SSD1306_WIDTH - ssd1306_text_width(text, scale)) / 2;
    int y = (SSD1306_HEIGHT - GLYPH_HEIGHT * scale) / 2;

    ssd1306_clear(oled);
    ssd1306_draw_text(oled, x, y, text, scale);
    esp_err_t err = ssd1306_flush(oled);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: update failed: %s", SCREEN_NAME[screen], esp_err_to_name(err));
    }
}

static void display_task(void *arg)
{
    (void)arg;
    display_msg_t msg;

    while (true) {
        if (xQueueReceive(s_display_queue, &msg, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (msg.screen >= SCREEN_COUNT || !s_ready[msg.screen]) {
            continue;
        }

        const char *text = NULL;
        if (msg.screen == SCREEN_ML && msg.value < sizeof(ML_TEXT) / sizeof(ML_TEXT[0])) {
            text = ML_TEXT[msg.value];
        } else if (msg.screen == SCREEN_CAMERA && msg.value < sizeof(CAMERA_TEXT) / sizeof(CAMERA_TEXT[0])) {
            text = CAMERA_TEXT[msg.value];
        }
        if (text != NULL) {
            draw_status(msg.screen, text);
        }
    }
}

static bool screen_start(int screen, i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        ESP_LOGE(TAG, "%s: no I2C bus available", SCREEN_NAME[screen]);
        return false;
    }
    esp_err_t err = ssd1306_init(&s_oled[screen], bus, DISPLAY_I2C_ADDR);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: ssd1306_init failed: %s", SCREEN_NAME[screen], esp_err_to_name(err));
        return false;
    }
    draw_status(screen, "STARTING");
    return true;
}

esp_err_t display_init(i2c_master_bus_handle_t shared_bus)
{
    // Screen 1 has its own bus
    i2c_master_bus_config_t cfg = {
        .i2c_port = DISPLAY_ML_I2C_PORT,
        .sda_io_num = DISPLAY_ML_SDA_GPIO,
        .scl_io_num = DISPLAY_ML_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t ml_bus = NULL;
    esp_err_t err = i2c_new_master_bus(&cfg, &ml_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not create the I2C bus for screen 1: %s", esp_err_to_name(err));
        ml_bus = NULL;
    }

    s_ready[SCREEN_ML] = screen_start(SCREEN_ML, ml_bus);
    s_ready[SCREEN_CAMERA] = screen_start(SCREEN_CAMERA, shared_bus);

    s_display_queue = xQueueCreate(DISPLAY_QUEUE_LEN, sizeof(display_msg_t));
    if (s_display_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(display_task, "display_task", DISPLAY_TASK_STACK, NULL,
                    DISPLAY_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Display started (screen 1: %s, screen 2: %s)",
             s_ready[SCREEN_ML] ? "ok" : "failed",
             s_ready[SCREEN_CAMERA] ? "ok" : "failed");
    return ESP_OK;
}

static void post(uint8_t screen, uint8_t value)
{
    if (s_display_queue == NULL) {
        return;
    }
    display_msg_t msg = {.screen = screen, .value = value};
    // Never block the caller: if the queue is full, the update is dropped
    xQueueSend(s_display_queue, &msg, 0);
}

void display_show_ml_state(display_ml_state_t state)
{
    post(SCREEN_ML, (uint8_t)state);
}

void display_show_camera_state(display_camera_state_t state)
{
    post(SCREEN_CAMERA, (uint8_t)state);
}