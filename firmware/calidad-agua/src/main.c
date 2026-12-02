#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_random.h"
#include "wifi_manager.h"
#include "mqtt_client.h"
#include <string.h>
#include <stdbool.h>
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "ml_classifier.h"
#include "i2c_bus.h"
#include "aht20.h"
#include "bh1750.h"
#include "vision.h"
#include "led_status.h"
#include "display.h"
#include "tft_display.h"
#include "driver/gpio.h"
#include "esp_pm.h"

static const char *TAG = "water";

#define SENSOR_PERIOD_MS      5000    // time between readings
#define HEARTBEAT_PERIOD_MS   30000   // how often the timer runs
#define MEASURE_TIMEOUT_MS    (3 * SENSOR_PERIOD_MS)   // max age of the last reading to consider "measuring OK"
#define VISION_PERIOD_MS      10000   // time between camera inferences

// Turbidity from the light sensor (BH1750).
// turbidity_relative = 1 - lux / LUX_CLEAN_WATER  (0 = clean, 1 = no light gets through)
// LUX_CLEAN_WATER MUST be calibrated: measure the lux with a glass of CLEAN water,
// with the phone flashlight fixed and the setup shielded from ambient light.
#define LUX_CLEAN_WATER       70.0f   // PROVISIONAL value: replace it after calibrating
// Provisional scale to approach the NTU range of the training dataset (0..~72).
// It is an approximation, not a real NTU measurement. Adjust it with tests.
#define TURBIDITY_SCALE       50.0f

// Struct with all the measurements of each sample
typedef struct {
    float tds;          // ppm
    float ph;
    float turbidity;    // relative value (light sensor), not NTU
    float temperature;  // °C
} reading_t;

// Enum with the possible states of water quality
typedef enum {
    WATER_CLEAN,
    WATER_DOUBTFUL,
    WATER_CONTAMINATED
} water_state_t;

// Kind of message travelling through mqtt_queue
typedef enum {
    MSG_READING,     // normal reading + state
    MSG_HEARTBEAT,   // periodic "I'm alive" message from the timer
    MSG_CAMERA       // best detection of the Grove Vision camera
} msg_type_t;

// Message sent to mqtt_task (from processing_task, vision_task or the heartbeat timer)
typedef struct {
    msg_type_t type;
    reading_t reading;      // used only by MSG_READING
    water_state_t state;    // used only by MSG_READING
    bool measuring_ok;      // used only by MSG_HEARTBEAT: false = no recent readings
    uint32_t uptime_s;      // used only by MSG_HEARTBEAT
    vision_result_t camera; // used only by MSG_CAMERA
} water_msg_t;

static QueueHandle_t sensors_queue;
static QueueHandle_t mqtt_queue;
static SemaphoreHandle_t sample_sem;
static SemaphoreHandle_t alert_off_sem;   // given by the button ISR or by the MQTT "alert_off" command, taken by alert_task

#define BUTTON_PIN            GPIO_NUM_4
#define BUTTON_DEBOUNCE_MS    200

// Tick of the last reading made by sensor_task (written by sensor_task, read by the timer)
static volatile TickType_t last_reading_tick;

// Whether each real sensor was found at boot (set once in app_main, before the tasks start)
static bool aht20_ok = false;
static bool bh1750_ok = false;
static bool vision_ok = false;

// Classification thresholds (provisional: recalibrate with the real sensors)
#define TDS_DOUBTFUL_PPM       300
#define TDS_CONTAMINATED_PPM   600
#define PH_DOUBTFUL_MIN        6.5f
#define PH_DOUBTFUL_MAX        8.5f
#define PH_CONTAMINATED_MIN    6.0f
#define PH_CONTAMINATED_MAX    9.0f
#define TURB_DOUBTFUL          1.0f
#define TURB_CONTAMINATED      4.0f
// ML probability limits (probability that the water "requires treatment")
#define ML_PROB_DOUBTFUL       0.40f   // below this: CLEAN
#define ML_PROB_CONTAMINATED   0.60f   // above this: CONTAMINATED

// Provisional rule-based classifier.
// Later this function will be replaced by the ML model.
static water_state_t classify(const reading_t *r)
{
    if (r->tds >= TDS_CONTAMINATED_PPM || r->ph < PH_CONTAMINATED_MIN ||
        r->ph > PH_CONTAMINATED_MAX || r->turbidity >= TURB_CONTAMINATED) {
        return WATER_CONTAMINATED;
    }
    if (r->tds >= TDS_DOUBTFUL_PPM || r->ph < PH_DOUBTFUL_MIN ||
        r->ph > PH_DOUBTFUL_MAX || r->turbidity >= TURB_DOUBTFUL) {
        return WATER_DOUBTFUL;
    }
    return WATER_CLEAN;
}

// ML-based classifier. If the model fails, it falls back to the rule-based one.
static water_state_t classify_ml(const reading_t *r, float *prob_out)
{
    float p = ml_classifier_predict(r->ph, r->tds, r->turbidity, r->temperature);
    *prob_out = p;

    if (p < 0.0f) {
        return classify(r);   // model error: use thresholds
    }
    if (p < ML_PROB_DOUBTFUL) {
        return WATER_CLEAN;
    }
    if (p <= ML_PROB_CONTAMINATED) {
        return WATER_DOUBTFUL;
    }
    return WATER_CONTAMINATED;
}

static const char *state_to_string(water_state_t s)
{
    switch (s) {
    case WATER_CLEAN:        return "CLEAN";
    case WATER_DOUBTFUL:     return "DOUBTFUL";
    case WATER_CONTAMINATED: return "CONTAMINATED";
    default:                 return "UNKNOWN";
    }
}

// Water state (ML) -> text shown on screen 1
static display_ml_state_t to_display_ml_state(water_state_t s)
{
    switch (s) {
    case WATER_CLEAN:    return DISPLAY_ML_CLEAN;
    case WATER_DOUBTFUL: return DISPLAY_ML_DOUBTFUL;
    default:             return DISPLAY_ML_CONTAMINATED;
    }
}

// Camera detection -> text shown on screen 2 (turbid is shown as CONTAMINATED)
static display_camera_state_t to_display_camera_state(const vision_result_t *r)
{
    if (!r->valid) {
        return DISPLAY_CAM_NONE;
    }
    return (r->target == VISION_CLASS_CLEAN) ? DISPLAY_CAM_CLEAN : DISPLAY_CAM_CONTAMINATED;
}

// Simulated readings (still pending the real sensors).
static float read_tds(void)         { return 150 + (esp_random() % 200); }            // ppm 150
static float read_ph(void)          { return 6.5f + (esp_random() % 20) / 10.0f; }

// Real turbidity from the BH1750: the less light goes through the glass, the more turbid.
// If a read fails (or the sensor was not found), it keeps the last valid value.
static float read_turbidity(void)
{
    static float last = 0.0f;

    if (!bh1750_ok) {
        return last;
    }

    float lux;
    if (bh1750_read(&lux) == ESP_OK) {
        float rel = 1.0f - lux / LUX_CLEAN_WATER;   // 0 = clean, 1 = opaque
        if (rel < 0.0f) rel = 0.0f;
        if (rel > 1.0f) rel = 1.0f;
        last = rel * TURBIDITY_SCALE;
        ESP_LOGI(TAG, "BH1750: %.1f lux -> turbidity %.1f", lux, last);
    } else {
        ESP_LOGW(TAG, "BH1750 read failed, using last value");
    }
    return last;
}

// Real temperature from the AHT20 (air temperature, not water).
// If a read fails (or the sensor was not found), it keeps the last valid value.
static float read_temperature(void)
{
    static float last = 22.0f;

    if (!aht20_ok) {
        return last;
    }

    float t, h;
    if (aht20_read(&t, &h) == ESP_OK) {
        last = t;
    } else {
        ESP_LOGW(TAG, "AHT20 read failed, using last value");
    }
    return last;
}

static reading_t read_sensors(void)
{
    reading_t r = {
        .tds         = read_tds(),
        .ph          = read_ph(),
        .turbidity   = read_turbidity(),
        .temperature = read_temperature(),
    };
    return r;
}

static void sensor_task(void *pvParameters)
{
    while (1) {
        // TDS and pH are still simulated; turbidity (BH1750) and temperature (AHT20) are real
        reading_t r = read_sensors();

        ESP_LOGI(TAG, "Generated: TDS=%.0f pH=%.1f Turb=%.1f T=%.1f",
                 r.tds, r.ph, r.turbidity, r.temperature);

        // Values sent through a queue and verification
        if (xQueueSend(sensors_queue, &r, 0) != pdTRUE) {
            ESP_LOGW(TAG, "Queue full, reading dropped");
        }
        last_reading_tick = xTaskGetTickCount();

        // Wait up to SENSOR_PERIOD_MS; wakes up earlier if the "sample" command gives the semaphore
        xSemaphoreTake(sample_sem, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

#define ALERT_CONSECUTIVE 3   // consecutive CONTAMINATED readings needed to raise the alert

// Alert actions: print a banner on the serial monitor and drive the red LED.
static void alert_raise(void)
{
    ESP_LOGW(TAG, "----------------------------------------");
    ESP_LOGW(TAG, "ALERT: WATER CONTAMINATED");
    ESP_LOGW(TAG, "----------------------------------------");
    led_status_show(LED_STATUS_CONTAMINATED);   // red LED on
}

static void alert_clear(void)
{
    ESP_LOGI(TAG, "----------------------------------------");
    ESP_LOGI(TAG, "ALERT CLEARED: WATER NO LONGER CONTAMINATED");
    ESP_LOGI(TAG, "----------------------------------------");
    led_status_show(LED_STATUS_OFF);            // LED off
}

// ISR: it only gives the semaphore (no logging, no LED, nothing slow).
// Presses closer than BUTTON_DEBOUNCE_MS are ignored (contact bounce).
static void IRAM_ATTR button_isr_handler(void *arg)
{
    static TickType_t last_tick = 0;
    TickType_t now = xTaskGetTickCountFromISR();

    if ((now - last_tick) < pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS)) {
        return;
    }
    last_tick = now;

    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(alert_off_sem, &woken);
    if (woken) {
        portYIELD_FROM_ISR(woken);
    }
}

static void button_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << BUTTON_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,   // pressed = falling edge
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    // The ISR service may already be installed by another component
    esp_err_t e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(e);
    }
    ESP_ERROR_CHECK(gpio_isr_handler_add(BUTTON_PIN, button_isr_handler, NULL));
}

// Blocks until the alert is silenced (physical button or MQTT "alert_off" command).
// It uses no timeout, so it stays blocked (no CPU, light sleep allowed) the rest of the time.
static void alert_task(void *pvParameters)
{
    while (1) {
        if (xSemaphoreTake(alert_off_sem, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "Alert silenced, LED off");
            led_status_show(LED_STATUS_OFF);
        }
    }
}

static void processing_task(void *pvParameters)
{
    reading_t r;
    int contaminated_count = 0;
    bool alert_active = false;

    while (1) {
        // Blocks here until a reading arrives (no CPU used while waiting)
        if (xQueueReceive(sensors_queue, &r, portMAX_DELAY) == pdTRUE) {
            float ml_prob;
            water_state_t state = classify_ml(&r, &ml_prob);
            water_state_t rule_state = classify(&r);
            ESP_LOGI(TAG, "ML probability=%.3f -> %s (rules say %s)",
                        ml_prob, state_to_string(state), state_to_string(rule_state));

            // Screen 1: state given by the ML model (non-blocking, it only posts to a queue)
            display_show_ml_state(to_display_ml_state(state));

            // TFT: current value of each magnitude as a gauge (non-blocking, it only posts to a queue)
            tft_readings_t tft = {
                .tds         = r.tds,
                .ph          = r.ph,
                .turbidity   = r.turbidity,
                .temperature = r.temperature,
            };
            tft_display_show_readings(&tft);

            if (state == WATER_CONTAMINATED) {
                contaminated_count++;
                if (contaminated_count >= ALERT_CONSECUTIVE && !alert_active) {
                    alert_active = true;
                    alert_raise();
                }
            } else {
                contaminated_count = 0;
                if (alert_active) {
                    alert_active = false;
                    alert_clear();
                }
            }

            ESP_LOGI(TAG, "Processed: TDS=%.0f pH=%.1f Turb=%.1f T=%.1f -> %s",
                     r.tds, r.ph, r.turbidity, r.temperature, state_to_string(state));

            // Non-blocking send: if the network side is slow, drop the message
            // instead of blocking the processing
            water_msg_t msg = { .type = MSG_READING, .reading = r, .state = state };
            if (xQueueSend(mqtt_queue, &msg, 0) != pdTRUE) {
                ESP_LOGW(TAG, "mqtt_queue full, message dropped");
            }
        }
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected, subscribing to commands");
        esp_mqtt_client_subscribe(event->client, "water/node1/cmd", 1);
        break;
    case MQTT_EVENT_DATA:
        if (event->data_len == strlen("sample") &&
            memcmp(event->data, "sample", event->data_len) == 0) {
            ESP_LOGI(TAG, "Command received: sample");
            xSemaphoreGive(sample_sem);
        } else if (event->data_len == strlen("alert_off") &&
                   memcmp(event->data, "alert_off", event->data_len) == 0) {
            ESP_LOGI(TAG, "Command received: alert_off");
            xSemaphoreGive(alert_off_sem);   // same effect as pressing the physical button
        } else {
            ESP_LOGW(TAG, "Unknown command (%d bytes)", event->data_len);
        }
        break;
    default:
        break;
    }
}

static void mqtt_task(void *pvParameters)
{
    // Wait for WiFi before consuming messages.
    while (!wifi_manager_wait_connected(pdMS_TO_TICKS(10000))) {
        ESP_LOGW(TAG, "mqtt_task: waiting for WiFi...");
    }
    ESP_LOGI(TAG, "mqtt_task: WiFi connected, start consuming messages");

    // Create and start the MQTT client
    // First address is home address --- Second address is hotspot address
    esp_mqtt_client_config_t mqtt_cfg = {.broker.address.uri = "mqtt://192.168.1.144",};
    //esp_mqtt_client_config_t mqtt_cfg = {.broker.address.uri = "mqtt://10.217.21.205",};

    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&mqtt_cfg);
    if (client == NULL) {
        ESP_LOGE(TAG, "Could not create the MQTT client");
        vTaskDelete(NULL);
    }
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID,
                                   mqtt_event_handler, NULL);
    esp_mqtt_client_start(client);

    water_msg_t msg;

    while (1) {
        // Blocks until processing_task (or the heartbeat timer) sends a message
        if (xQueueReceive(mqtt_queue, &msg, portMAX_DELAY) == pdTRUE) {
            char payload[24];

            if (msg.type == MSG_READING) {
                ESP_LOGI(TAG, "MQTT publish: tds=%.0f ph=%.1f turb=%.1f temp=%.1f state=%s",
                         msg.reading.tds, msg.reading.ph, msg.reading.turbidity,
                         msg.reading.temperature, state_to_string(msg.state));

                esp_mqtt_client_publish(client, "water/node1/state",
                                        state_to_string(msg.state), 0, 1, 0);

                snprintf(payload, sizeof(payload), "%.0f", msg.reading.tds);
                esp_mqtt_client_publish(client, "water/node1/tds", payload, 0, 0, 0);

                snprintf(payload, sizeof(payload), "%.1f", msg.reading.ph);
                esp_mqtt_client_publish(client, "water/node1/ph", payload, 0, 0, 0);

                snprintf(payload, sizeof(payload), "%.1f", msg.reading.turbidity);
                esp_mqtt_client_publish(client, "water/node1/turbidity", payload, 0, 0, 0);

                snprintf(payload, sizeof(payload), "%.1f", msg.reading.temperature);
                esp_mqtt_client_publish(client, "water/node1/temperature", payload, 0, 0, 0);

            } else if (msg.type == MSG_HEARTBEAT) {
                if (msg.measuring_ok) {
                    snprintf(payload, sizeof(payload), "OK %lu", (unsigned long)msg.uptime_s);
                } else {
                    snprintf(payload, sizeof(payload), "NO_READINGS");
                }
                ESP_LOGI(TAG, "MQTT heartbeat: %s", payload);
                esp_mqtt_client_publish(client, "water/node1/heartbeat", payload, 0, 0, 0);

            } else if (msg.type == MSG_CAMERA) {
                if (msg.camera.valid) {
                    snprintf(payload, sizeof(payload), "%s %u",
                             msg.camera.target == VISION_CLASS_CLEAN ? "clean" : "turbid",
                             msg.camera.confidence);
                } else {
                    snprintf(payload, sizeof(payload), "none");
                }
                ESP_LOGI(TAG, "MQTT camera: %s", payload);
                esp_mqtt_client_publish(client, "water/node1/camera", payload, 0, 0, 0);
            }
        }
    }
}

// Runs in the FreeRTOS timer service task: it must never block.
// It only checks the last reading age and drops a message in mqtt_queue.
static void heartbeat_timer_cb(TimerHandle_t timer)
{
    // Read the last reading tick FIRST and the current tick AFTER:
    // sensor_task may update the variable at any time, and this order
    // guarantees now >= last (no unsigned wrap-around).
    TickType_t last = last_reading_tick;
    TickType_t now = xTaskGetTickCount();
    bool ok = (now - last) < pdMS_TO_TICKS(MEASURE_TIMEOUT_MS);

    if (!ok) {
        ESP_LOGW(TAG, "----------------------------------------");
        ESP_LOGW(TAG, "WARNING: NO RECENT READINGS FROM SENSORS");
        ESP_LOGW(TAG, "----------------------------------------");
    }

    water_msg_t msg = {
        .type = MSG_HEARTBEAT,
        .measuring_ok = ok,
        .uptime_s = (uint32_t)(now / configTICK_RATE_HZ),
    };
    xQueueSend(mqtt_queue, &msg, 0);
}

// Grove Vision AI V1: runs one inference every VISION_PERIOD_MS and sends the
// best detection (clean / turbid + confidence) to mqtt_task.
static void vision_task(void *pvParameters)
{
    // Let WiFi and the other sensors settle before using the shared I2C bus
    vTaskDelay(pdMS_TO_TICKS(5000));
    vision_recover();   // reboots the module if it was left in a bad state

    int failures = 0;
    while (1) {
        vision_result_t best;
        if (vision_classify_once(&best) == ESP_OK) {
            failures = 0;

            // Screen 2: state given by the camera (non-blocking, it only posts to a queue)
            display_show_camera_state(to_display_camera_state(&best));

            water_msg_t msg = { .type = MSG_CAMERA, .camera = best };
            if (xQueueSend(mqtt_queue, &msg, 0) != pdTRUE) {
                ESP_LOGW(TAG, "mqtt_queue full, camera message dropped");
            }
        } else {
            failures++;
            ESP_LOGW(TAG, "Camera inference failed (%d in a row)", failures);
            vision_recover();   // if an inference gets stuck, reboot the module
        }
        vTaskDelay(pdMS_TO_TICKS(VISION_PERIOD_MS));
    }
}

void app_main(void)
{
    // Silence all components except our own tag
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set(TAG, ESP_LOG_INFO);
    esp_log_level_set("mqtt_client", ESP_LOG_INFO);
    esp_log_level_set("ML_CLASSIFIER", ESP_LOG_INFO);
    esp_log_level_set("i2c_bus", ESP_LOG_INFO);
    esp_log_level_set("aht20", ESP_LOG_INFO);
    esp_log_level_set("bh1750", ESP_LOG_INFO);
    esp_log_level_set("vision", ESP_LOG_INFO);
    esp_log_level_set("display", ESP_LOG_INFO);
    esp_log_level_set("tft_display", ESP_LOG_INFO);
    esp_log_level_set("ili9341", ESP_LOG_INFO);

    // Power management: scale the CPU frequency and enter light sleep when idle
#ifdef CONFIG_PM_ENABLE
    esp_pm_config_esp32_t pm_config = {
        .max_freq_mhz = 240,
        .min_freq_mhz = 80,
        .light_sleep_enable = true,
    };
    ESP_ERROR_CHECK(esp_pm_configure(&pm_config));
    ESP_LOGI(TAG, "Power management enabled (80-240 MHz, light sleep)");
#else
    ESP_LOGW(TAG, "Power management NOT enabled: CONFIG_PM_ENABLE is missing");
#endif

    // Shared I2C bus (it must exist before any sensor driver)
    ESP_ERROR_CHECK(i2c_bus_init());
    i2c_bus_scan();   // debug only: remove it once the Grove Vision is integrated

    // Grove Vision AI V1: attach it to the bus (inferences run later in vision_task)
    vision_ok = (vision_init() == ESP_OK);
    if (!vision_ok) {
        ESP_LOGW(TAG, "vision_init failed: Grove Vision not attached to the bus");
    }

    // Real sensors. If one is not found, the board keeps running and that value
    // stays at its last/default value (no reboot loop).
    esp_err_t err = aht20_init();
    aht20_ok = (err == ESP_OK);
    if (!aht20_ok) {
        ESP_LOGW(TAG, "AHT20 not found (%s): temperature will not be real", esp_err_to_name(err));
    }

    err = bh1750_init();
    bh1750_ok = (err == ESP_OK);
    if (!bh1750_ok) {
        ESP_LOGW(TAG, "BH1750 not found (%s): turbidity will not be real", esp_err_to_name(err));
    }

    // OLED screens: screen 2 (camera) is added to the shared I2C bus (GPIO 21/22),
    // screen 1 (ML) creates its own bus (GPIO 5/13). If a screen fails, the system keeps running.
    i2c_master_bus_handle_t shared_bus = NULL;
    if (i2c_master_get_bus_handle(I2C_NUM_0, &shared_bus) != ESP_OK) {
        ESP_LOGW(TAG, "Could not get the shared I2C bus: screen 2 will not work");
        shared_bus = NULL;
    }
    if (display_init(shared_bus) != ESP_OK) {
        ESP_LOGW(TAG, "display_init failed: the screens will not work");
    }

    // TFT 2.8" (SPI on GPIO 14/25/26/27/16): four gauges with the current readings.
    // If it fails, the system keeps running without it.
    if (tft_display_init() != ESP_OK) {
        ESP_LOGW(TAG, "tft_display_init failed: the TFT will not work");
    }

    // Alert LED (starts turned off)
    led_status_init();

    // TinyML model initialization
    if (ml_classifier_init()) {
        ESP_LOGI(TAG, "TinyML model initialized successfully");
    }
    else {
        ESP_LOGE(TAG, "TinyML initialization failed");
    }

    sensors_queue = xQueueCreate(10, sizeof(reading_t));
    if (sensors_queue == NULL) {
        ESP_LOGE(TAG, "Could not create the queue");
        return;
    }

    mqtt_queue = xQueueCreate(10, sizeof(water_msg_t));
    if (mqtt_queue == NULL) {
        ESP_LOGE(TAG, "Could not create the mqtt queue");
        return;
    }
    sample_sem = xSemaphoreCreateBinary();
    if (sample_sem == NULL) {
        ESP_LOGE(TAG, "Could not create the sample semaphore");
        return;
    }

    alert_off_sem = xSemaphoreCreateBinary();
    if (alert_off_sem == NULL) {
        ESP_LOGE(TAG, "Could not create the alert_off semaphore");
        return;
    }
    last_reading_tick = xTaskGetTickCount();

    xTaskCreate(sensor_task,     "sensors",    4096, NULL, 5, NULL);
    xTaskCreate(processing_task, "processing", 8192, NULL, 4, NULL);
    xTaskCreate(alert_task,      "alert",      3072, NULL, 3, NULL);
    if (vision_ok) {
        xTaskCreate(vision_task, "vision",     4096, NULL, 2, NULL);
    }
    button_init();

    // WiFi init creates the event group that mqtt_task waits on,
    // so it must run before mqtt_task is created.
    // Sensing and processing are already running, so they never depend on the network.
    wifi_manager_init();

    xTaskCreate(mqtt_task, "mqtt", 4096, NULL, 3, NULL);

    TimerHandle_t hb_timer = xTimerCreate("heartbeat", pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS),
                                          pdTRUE, NULL, heartbeat_timer_cb);
    if (hb_timer == NULL || xTimerStart(hb_timer, 0) != pdPASS) {
        ESP_LOGE(TAG, "Could not start the heartbeat timer");
    }
}