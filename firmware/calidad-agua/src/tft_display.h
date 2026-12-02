#pragma once

#include "esp_err.h"

// Current value of each magnitude shown on the TFT
typedef struct {
    float tds;          // ppm
    float ph;
    float turbidity;    // relative value (light sensor), not NTU
    float temperature;  // degrees Celsius
} tft_readings_t;

// Initializes the TFT, draws the four empty gauges ("--") and starts tft_display_task.
// If it fails, the rest of the system keeps working: tft_display_show_readings() then does nothing.
esp_err_t tft_display_init(void);

// Requests a screen update with the latest readings. It returns immediately: it only posts to a
// queue of length 1 that always keeps the newest readings, so it is safe to call from
// processing_task and it never blocks.
void tft_display_show_readings(const tft_readings_t *readings);