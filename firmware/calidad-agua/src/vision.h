#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

// Grove Vision AI V1 (Himax HX6537-A), I2C address 0x62.
// The protocol comes from the Seeed_Arduino_GroveAI library (CRC disabled).

// Attaches the module to the shared I2C bus.
esp_err_t vision_init(void);

// Step 1 (read only, it changes nothing in the module):
// logs ID, version, state, algorithm, model and confidence.
esp_err_t vision_log_info(void);

// Step 2: runs ONE inference with the current model and logs every detection
// (object detection algorithm: box, confidence and class).
esp_err_t vision_detect_once(void);

// Class ids of the water model (order in data.yaml: clean, turbid).
#define VISION_CLASS_CLEAN   0
#define VISION_CLASS_TURBID  1

// Best detection of one inference (highest confidence).
typedef struct {
    bool valid;            // false when the model found nothing
    uint8_t target;        // VISION_CLASS_CLEAN or VISION_CLASS_TURBID
    uint8_t confidence;    // 0..100
} vision_result_t;

// Runs ONE inference and returns only the best detection in `out`.
esp_err_t vision_classify_once(vision_result_t *out);

// Step 3: selects the model used by the module (0x00 and 0x11 = factory models,
// 1..4 = models copied by the user as .uf2). The choice is saved in the module
// and the module reboots, like the Arduino library does. Use 1 to go back.
esp_err_t vision_select_model(uint8_t model);

// Step 4: if the module is not idle (or does not answer), reboots it with the
// module's own reset command and checks that it comes back idle.
esp_err_t vision_recover(void);