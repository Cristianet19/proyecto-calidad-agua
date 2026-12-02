#pragma once

#include "esp_err.h"

// How good or bad a magnitude is. It only decides the color of its box on the screen.
typedef enum {
    TFT_LEVEL_NONE = 0,   // No judgement (neutral blue), e.g. air temperature
    TFT_LEVEL_OK,         // Green
    TFT_LEVEL_WARNING,    // Amber
    TFT_LEVEL_BAD,        // Red
} tft_level_t;

// Current value of each magnitude plus its level (computed by the caller)
typedef struct {
    float tds;                    // ppm
    float ph;
    float turbidity;              // relative value (light sensor), not NTU
    float temperature;            // degrees Celsius
    tft_level_t tds_level;
    tft_level_t ph_level;
    tft_level_t turbidity_level;
    tft_level_t temperature_level;
} tft_readings_t;

// Initializes the TFT, draws the four empty boxes ("--") and starts tft_display_task.
// If it fails, the rest of the system keeps working (just do not call tft_display_show_readings()).
esp_err_t tft_display_init(void);

// Requests a screen update with the latest readings. It returns immediately: it only
// posts to a queue of length 1 that always keeps the newest readings, so it is safe to
// call from processing_task and it never blocks.
void tft_display_show_readings(const tft_readings_t *readings);