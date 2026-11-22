#include "vision.h"
#include <string.h>
#include <stdbool.h>
#include "i2c_bus.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define VISION_ADDR           0x62
#define VISION_SPEED_HZ       100000
#define VISION_STEP_MS        40     // the module needs a pause between write and read
#define VISION_TIMEOUT_MS     200
#define VISION_MAX_PARAM      4

#define VISION_RUNNING_TIMEOUT_MS   1000   // wait for the module to start the inference
#define VISION_IDLE_TIMEOUT_MS      3000   // wait for the inference to finish
#define VISION_REBOOT_MS            3000   // time given to the module to reboot
#define VISION_MAX_RESULTS          8      // detections read per inference
#define VISION_DETECTION_BYTES      10     // x,y,w,h (uint16) + confidence + target

// Features and commands (from Seeed_Arduino_GroveAI.h)
#define FEATURE_SYSTEM            0x80
#define FEATURE_ALGO              0xA0

#define CMD_SYS_READ_VERSION      0x01   // 2 bytes
#define CMD_SYS_READ_ID           0x02   // 2 bytes
#define CMD_SYS_READ_STATE        0x03   // 1 byte
#define CMD_SYS_RESET             0x20   // reboots the module
#define CMD_ALGO_READ_ALGO        0x00   // 1 byte: 0 detection, 1 counting, 2 classification
#define CMD_ALGO_READ_MODEL       0x10   // 1 byte
#define CMD_ALGO_WRITE_MODEL      0x11   // 1 byte
#define CMD_ALGO_READ_CONFIDENCE  0x40   // 1 byte
#define CMD_ALGO_INVOKE           0xA0   // run one inference
#define CMD_ALGO_READ_RET_LEN     0xA1   // 2 bytes: number of results
#define CMD_ALGO_READ_RET         0xA2   // param: index (2 bytes), then the result bytes
#define CMD_ALGO_CONFIG_SAVE      0xEE   // saves the configuration in the module

// Module states
#define STATE_IDLE                0
#define STATE_RUNNING             1
#define STATE_ERROR               2

static const char *TAG = "vision";
static i2c_master_dev_handle_t s_dev = NULL;

esp_err_t vision_init(void)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VISION_ADDR,
        .scl_speed_hz = VISION_SPEED_HZ,
    };
    return i2c_master_bus_add_device(i2c_bus_get(), &cfg, &s_dev);
}

// Write: pause, then send [feature, cmd, data...].
static esp_err_t vision_write_data(uint8_t feature, uint8_t cmd,
                                   const uint8_t *data, size_t len)
{
    uint8_t req[2 + VISION_MAX_PARAM];
    if (len > VISION_MAX_PARAM) return ESP_ERR_INVALID_SIZE;

    req[0] = feature;
    req[1] = cmd;
    if (len > 0) memcpy(req + 2, data, len);

    vTaskDelay(pdMS_TO_TICKS(VISION_STEP_MS));
    return i2c_master_transmit(s_dev, req, 2 + len, VISION_TIMEOUT_MS);
}

static esp_err_t vision_write(uint8_t feature, uint8_t cmd)
{
    return vision_write_data(feature, cmd, NULL, 0);
}

// Read: pause, send [feature, cmd, params...], pause, read len bytes.
static esp_err_t vision_read(uint8_t feature, uint8_t cmd,
                             const uint8_t *param, size_t param_len,
                             uint8_t *buf, size_t len)
{
    uint8_t req[2 + VISION_MAX_PARAM];
    if (param_len > VISION_MAX_PARAM) return ESP_ERR_INVALID_SIZE;

    req[0] = feature;
    req[1] = cmd;
    if (param_len > 0) memcpy(req + 2, param, param_len);

    vTaskDelay(pdMS_TO_TICKS(VISION_STEP_MS));
    esp_err_t err = i2c_master_transmit(s_dev, req, 2 + param_len, VISION_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(VISION_STEP_MS));
    return i2c_master_receive(s_dev, buf, len, VISION_TIMEOUT_MS);
}

esp_err_t vision_log_info(void)
{
    uint8_t b[2];
    uint8_t state, algo, model, confidence;
    esp_err_t err;

    err = vision_read(FEATURE_SYSTEM, CMD_SYS_READ_ID, NULL, 0, b, 2);
    if (err != ESP_OK) { ESP_LOGW(TAG, "read id failed: %s", esp_err_to_name(err)); return err; }
    uint16_t id = ((uint16_t)b[0] << 8) | b[1];

    err = vision_read(FEATURE_SYSTEM, CMD_SYS_READ_VERSION, NULL, 0, b, 2);
    if (err != ESP_OK) { ESP_LOGW(TAG, "read version failed: %s", esp_err_to_name(err)); return err; }
    uint16_t version = ((uint16_t)b[0] << 8) | b[1];

    err = vision_read(FEATURE_SYSTEM, CMD_SYS_READ_STATE, NULL, 0, &state, 1);
    if (err != ESP_OK) { ESP_LOGW(TAG, "read state failed: %s", esp_err_to_name(err)); return err; }

    err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_ALGO, NULL, 0, &algo, 1);
    if (err != ESP_OK) { ESP_LOGW(TAG, "read algo failed: %s", esp_err_to_name(err)); return err; }

    err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_MODEL, NULL, 0, &model, 1);
    if (err != ESP_OK) { ESP_LOGW(TAG, "read model failed: %s", esp_err_to_name(err)); return err; }

    err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_CONFIDENCE, NULL, 0, &confidence, 1);
    if (err != ESP_OK) { ESP_LOGW(TAG, "read confidence failed: %s", esp_err_to_name(err)); return err; }

    ESP_LOGI(TAG, "id=0x%04X version=0x%04X state=%u algo=%u model=%u confidence=%u",
             id, version, state, algo, model, confidence);
    return ESP_OK;
}

// Polls the module state until it reaches `want`.
// Returns ESP_OK when reached, ESP_FAIL if the module reports an error,
// ESP_ERR_TIMEOUT if it takes too long.
static esp_err_t vision_wait_state(uint8_t want, uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        uint8_t state = 0xFF;
        esp_err_t err = vision_read(FEATURE_SYSTEM, CMD_SYS_READ_STATE, NULL, 0, &state, 1);
        if (err != ESP_OK) return err;

        if (state == STATE_ERROR) {
            ESP_LOGW(TAG, "module reports ERROR state");
            return ESP_FAIL;
        }
        if (state == want) return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}

// Runs one inference. If `best` is not NULL, it receives the detection with
// the highest confidence.
static esp_err_t vision_run(vision_result_t *best)
{
    if (best != NULL) {
        best->valid = false;
        best->target = 0;
        best->confidence = 0;
    }

    esp_err_t err = vision_write(FEATURE_ALGO, CMD_ALGO_INVOKE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "invoke failed: %s", esp_err_to_name(err));
        return err;
    }

    // Same order as the Arduino library: first RUNNING, then back to IDLE (finished)
    err = vision_wait_state(STATE_RUNNING, VISION_RUNNING_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "module did not reach RUNNING: %s", esp_err_to_name(err));
        return err;
    }
    err = vision_wait_state(STATE_IDLE, VISION_IDLE_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "module did not go back to IDLE: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t b[2];
    err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_RET_LEN, NULL, 0, b, 2);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "read result length failed: %s", esp_err_to_name(err));
        return err;
    }
    uint16_t count = ((uint16_t)b[0] << 8) | b[1];
    ESP_LOGI(TAG, "inference done: %u detection(s)", count);

    for (uint16_t i = 0; i < count && i < VISION_MAX_RESULTS; i++) {
        const uint8_t index[2] = { (uint8_t)(i >> 8), (uint8_t)(i & 0xFF) };
        uint8_t r[VISION_DETECTION_BYTES];

        err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_RET, index, sizeof(index),
                          r, sizeof(r));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "read result %u failed: %s", i, esp_err_to_name(err));
            return err;
        }

        // Layout (little endian): x, y, w, h as uint16, then confidence and target
        uint16_t x = r[0] | (r[1] << 8);
        uint16_t y = r[2] | (r[3] << 8);
        uint16_t w = r[4] | (r[5] << 8);
        uint16_t h = r[6] | (r[7] << 8);
        ESP_LOGI(TAG, "  #%u target=%u confidence=%u box x=%u y=%u w=%u h=%u",
                 i, r[9], r[8], x, y, w, h);

        if (best != NULL && (!best->valid || r[8] > best->confidence)) {
            best->valid = true;
            best->target = r[9];
            best->confidence = r[8];
        }
    }
    return ESP_OK;
}

esp_err_t vision_detect_once(void)
{
    return vision_run(NULL);
}

esp_err_t vision_classify_once(vision_result_t *out)
{
    if (out == NULL) return ESP_ERR_INVALID_ARG;
    return vision_run(out);
}

esp_err_t vision_select_model(uint8_t model)
{
    uint8_t current = 0xFF;
    esp_err_t err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_MODEL, NULL, 0, &current, 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "read model failed: %s", esp_err_to_name(err));
        return err;
    }
    if (current == model) {
        ESP_LOGI(TAG, "already using model %u", model);
        return ESP_OK;
    }

    err = vision_write_data(FEATURE_ALGO, CMD_ALGO_WRITE_MODEL, &model, 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "write model failed: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t check = 0xFF;
    err = vision_read(FEATURE_ALGO, CMD_ALGO_READ_MODEL, NULL, 0, &check, 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "read model back failed: %s", esp_err_to_name(err));
        return err;
    }
    if (check != model) {
        ESP_LOGW(TAG, "module did not accept model %u (it keeps %u)", model, check);
        return ESP_FAIL;
    }

    // Save the choice in the module and reboot it, like the Arduino library does
    err = vision_write(FEATURE_ALGO, CMD_ALGO_CONFIG_SAVE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "config save failed: %s", esp_err_to_name(err));
        return err;
    }
    err = vision_wait_state(STATE_IDLE, VISION_IDLE_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "config save not confirmed (%s), rebooting anyway", esp_err_to_name(err));
    }

    err = vision_write(FEATURE_SYSTEM, CMD_SYS_RESET);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "reset failed: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(VISION_REBOOT_MS));

    ESP_LOGI(TAG, "model %u selected and saved (was %u)", model, current);
    return ESP_OK;
}

esp_err_t vision_recover(void)
{
    uint8_t state = 0xFF;
    esp_err_t err = vision_read(FEATURE_SYSTEM, CMD_SYS_READ_STATE, NULL, 0, &state, 1);
    if (err == ESP_OK && state == STATE_IDLE) {
        ESP_LOGI(TAG, "module is idle, nothing to recover");
        return ESP_OK;
    }

    ESP_LOGW(TAG, "module state=%u (read: %s), rebooting it", state, esp_err_to_name(err));
    err = vision_write(FEATURE_SYSTEM, CMD_SYS_RESET);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "reset failed: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(VISION_REBOOT_MS));

    state = 0xFF;
    err = vision_read(FEATURE_SYSTEM, CMD_SYS_READ_STATE, NULL, 0, &state, 1);
    ESP_LOGI(TAG, "after reboot: state=%u (read: %s)", state, esp_err_to_name(err));
    return (err == ESP_OK && state == STATE_IDLE) ? ESP_OK : ESP_FAIL;
}