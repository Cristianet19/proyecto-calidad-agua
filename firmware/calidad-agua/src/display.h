#pragma once
 
#include "driver/i2c_master.h"
#include "esp_err.h"
 
// Screen 1 (ML state): its own I2C bus
#define DISPLAY_ML_I2C_PORT I2C_NUM_1
#define DISPLAY_ML_SDA_GPIO 5
#define DISPLAY_ML_SCL_GPIO 13
 
// Screen 2 (camera state): shared I2C bus (GPIO 21/22), created elsewhere and passed to display_init()
#define DISPLAY_I2C_ADDR    0x3C
 
// States that screen 1 can show (result of the ML model)
typedef enum {
    DISPLAY_ML_CLEAN = 0,
    DISPLAY_ML_DOUBTFUL,
    DISPLAY_ML_CONTAMINATED,
} display_ml_state_t;
 
// States that screen 2 can show (result of the Grove Vision AI camera)
typedef enum {
    DISPLAY_CAM_CLEAN = 0,
    DISPLAY_CAM_CONTAMINATED,
    DISPLAY_CAM_NONE,          // The camera did not detect anything
} display_camera_state_t;
 
// Initializes both screens and starts display_task.
// shared_bus: handle of the existing I2C bus on GPIO 21/22 (screen 2 is added to it).
// Screen 1 creates its own bus (DISPLAY_ML_*). If a screen fails to start, the error is
// logged and the rest of the system keeps working.
esp_err_t display_init(i2c_master_bus_handle_t shared_bus);
 
// Request a screen update. Both functions return immediately (they only post to a queue),
// so they are safe to call from processing_task and vision_task.
void display_show_ml_state(display_ml_state_t state);
void display_show_camera_state(display_camera_state_t state);