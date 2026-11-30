/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "imu_module.h"
#include "bus_diagnostics.h"
#include "barometer_module.h"
#include "sensor_events.h"
#include <math.h>
#include <string.h>
#include "telemetry.h"
#include "lumi_bsp.h"
#include "freertos/queue.h"
#include "nvs.h"

#define SAMPLE_INTERVAL_MS 50
#define ACCEL_THRESHOLD_COUNT 5
#define ACCEL_THRESHOLD 30.0f
// Moving average and EMA parameters
#define MOV_AVG_SIZE 20    // moving average buffer for accel z axis, adjust as needed

static float g_mov_avg_buffer[MOV_AVG_SIZE] = {0}; // buffer for moving average of accel z axis
static const float ema_alpha = 0.4f;         // smoothing factor for EMA
static const float mg_to_mps2 = 0.00980665f; // conversion from mg to m/s^2
static float gravity_error = 1015.0f; // average accel z value at rest [mg], set by the gravity calibration (guarded by s_cal_lock)
static bool moving_detect_armed = false; // flag to indicate if the IMU has been calibrated
static bool vel_estimator_initialized = false;
static float prev_avg_az = 0.0f;
static int64_t prev_timestamp_ms = 0;

static uint32_t above_threshold_count = 0; // counter for how many times the filtered accel z axis exceeds the threshold

static esp_err_t calc_velocity_z(float curr_avg_az, float *vz);
static esp_err_t calc_altitude(float vz, float *height);

/*******************************************************************************
 * Gravity calibration (see imu_module.h)
 *
 * Requested by the MQTT task, run by imu_task on its own samples. Everything
 * shared between the two (gravity_error and the s_cal_* fields below) is
 * guarded by s_cal_lock; the running sums are only touched by imu_task.
 *******************************************************************************/
#define IMU_NVS_NAMESPACE       "imu"
#define IMU_NVS_KEY_GRAVITY     "gravity"
// A result outside this window means the sensor is tilted or was moving, and
// is rejected (offset unchanged).
#define GRAVITY_OFFSET_MIN_MG   800.0f
#define GRAVITY_OFFSET_MAX_MG   1200.0f
// Minimum valid samples in the window (100 at SAMPLE_INTERVAL_MS = 50).
#define GRAVITY_CAL_MIN_SAMPLES 50

static portMUX_TYPE s_cal_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_cal_requested = false;
static imu_cal_status_t s_cal_status = IMU_CAL_NONE;
static imu_cal_done_cb_t s_cal_done_cb = NULL;

void imu_config_init(void)
{
    float stored = 0.0f;
    size_t len = sizeof(stored);
    nvs_handle_t nvs;
    if (nvs_open(IMU_NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        if (nvs_get_blob(nvs, IMU_NVS_KEY_GRAVITY, &stored, &len) == ESP_OK && len == sizeof(stored)) {
            taskENTER_CRITICAL(&s_cal_lock);
            gravity_error = stored;
            taskEXIT_CRITICAL(&s_cal_lock);
        }
        nvs_close(nvs);
    }
    ESP_LOGI("IMU", "Gravity offset: %.1f mg", gravity_error);
}

static void gravity_offset_store(float offset_mg)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(IMU_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, IMU_NVS_KEY_GRAVITY, &offset_mg, sizeof(offset_mg));
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW("IMU", "Could not store gravity offset: %s", esp_err_to_name(err));
    }
}

esp_err_t imu_start_gravity_calibration(imu_cal_done_cb_t done_cb)
{
    esp_err_t ret = ESP_OK;
    taskENTER_CRITICAL(&s_cal_lock);
    if (s_cal_status == IMU_CAL_RUNNING) {
        ret = ESP_ERR_INVALID_STATE;
    } else {
        s_cal_requested = true;
        s_cal_status = IMU_CAL_RUNNING;
        s_cal_done_cb = done_cb;
    }
    taskEXIT_CRITICAL(&s_cal_lock);
    return ret;
}

void imu_get_gravity_calibration(float *offset_mg, imu_cal_status_t *status)
{
    taskENTER_CRITICAL(&s_cal_lock);
    if (offset_mg != NULL) {
        *offset_mg = gravity_error;
    }
    if (status != NULL) {
        *status = s_cal_status;
    }
    taskEXIT_CRITICAL(&s_cal_lock);
}

static inline float gravity_offset_get(void)
{
    taskENTER_CRITICAL(&s_cal_lock);
    float offset = gravity_error;
    taskEXIT_CRITICAL(&s_cal_lock);
    return offset;
}

// Feeds one raw accel-z sample [mg] into a running calibration. Called by
// imu_task after every successful read; does nothing unless one is requested.
static void handle_gravity_calibration(const imu_data_payload_t *payload)
{
    static bool active = false;
    static int64_t start_us = 0;
    static double sum_az = 0.0;
    static uint32_t n_samples = 0;

    if (!active) {
        taskENTER_CRITICAL(&s_cal_lock);
        bool requested = s_cal_requested;
        s_cal_requested = false;
        taskEXIT_CRITICAL(&s_cal_lock);
        if (!requested) {
            return;
        }
        active = true;
        start_us = esp_timer_get_time();
        sum_az = 0.0;
        n_samples = 0;
        ESP_LOGI("IMU", "Gravity calibration started (%d ms)", IMU_GRAVITY_CAL_DURATION_MS);
    }

    sum_az += payload->az;
    n_samples++;

    if (esp_timer_get_time() - start_us < (int64_t)IMU_GRAVITY_CAL_DURATION_MS * 1000) {
        return;
    }
    active = false;

    const float mean_az = (float)(sum_az / (double)n_samples);
    const bool ok = n_samples >= GRAVITY_CAL_MIN_SAMPLES &&
                    mean_az >= GRAVITY_OFFSET_MIN_MG && mean_az <= GRAVITY_OFFSET_MAX_MG;

    taskENTER_CRITICAL(&s_cal_lock);
    if (ok) {
        gravity_error = mean_az;
    }
    s_cal_status = ok ? IMU_CAL_DONE : IMU_CAL_FAILED;
    imu_cal_done_cb_t cb = s_cal_done_cb;
    s_cal_done_cb = NULL;
    taskEXIT_CRITICAL(&s_cal_lock);

    if (ok) {
        gravity_offset_store(mean_az);
        ESP_LOGI("IMU", "Gravity calibration done: %.1f mg from %u samples", mean_az, (unsigned)n_samples);
    } else {
        ESP_LOGW("IMU", "Gravity calibration rejected: %.1f mg from %u samples (needs %.0f..%.0f mg, >= %d samples)",
                 mean_az, (unsigned)n_samples, GRAVITY_OFFSET_MIN_MG, GRAVITY_OFFSET_MAX_MG, GRAVITY_CAL_MIN_SAMPLES);
    }

    if (cb != NULL) {
        cb(ok ? IMU_CAL_DONE : IMU_CAL_FAILED);
    }
}

/*******************************************************************************
 * Door-state event subscription (see sensor_events.h)
 *
 * The event handler itself must never block the shared sensor event loop
 * task, so it only pushes into this queue; imu_task does the actual (fast,
 * non-blocking) state update from its own task context.
 *******************************************************************************/
#define DOOR_STATE_QUEUE_LEN 4
static QueueHandle_t s_door_state_queue = NULL;

static void on_door_state_event(void *arg, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)arg;
    (void)base;
    (void)id;
    tof_state_t state = *(tof_state_t *)event_data;
    if (xQueueSend(s_door_state_queue, &state, 0) != pdTRUE) {
        ESP_LOGW("IMU", "Door-state queue full, dropping event (state=%d)", (int)state);
    }
}

esp_err_t imu_events_subscribe(void)
{
    if (s_door_state_queue == NULL) {
        s_door_state_queue = xQueueCreate(DOOR_STATE_QUEUE_LEN, sizeof(tof_state_t));
        if (s_door_state_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    return esp_event_handler_register_with(g_sensor_event_loop, SENSOR_EVENTS,
                                            SENSOR_EVENT_DOOR_STATE_CHANGED,
                                            on_door_state_event, NULL);
}

static inline esp_err_t read_imu_data(lsm6dsox_handle_t *imu, imu_data_payload_t *imu_data) {
    if (imu == NULL || imu_data == NULL) {
        ESP_LOGE("IMU", "Invalid arguments for reading IMU data");
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(lumi_i2c1_mutex, portMAX_DELAY);
    esp_err_t err = lsm6dsox_read_accel(imu, &imu_data->ax, &imu_data->ay, &imu_data->az);
    if (err != ESP_OK) {
        ESP_LOGE("IMU", "Accel read failed: %s", esp_err_to_name(err));
        bus_diag_i2c_error(1, err, "lsm6dsox_read_accel");
        xSemaphoreGive(lumi_i2c1_mutex);
        return err;
    }
    err = lsm6dsox_read_gyro(imu, &imu_data->gx, &imu_data->gy, &imu_data->gz);
    if (err != ESP_OK) {
        ESP_LOGE("IMU", "Gyro read failed: %s", esp_err_to_name(err));
        bus_diag_i2c_error(1, err, "lsm6dsox_read_gyro");
        xSemaphoreGive(lumi_i2c1_mutex);
        return err;
    }
    xSemaphoreGive(lumi_i2c1_mutex);
    return ESP_OK;
}

static inline esp_err_t filter (float new_value, float *result) {
    static size_t index = 0;
    static bool ema_initialized = false;
    static float ema_value = 0.0f;

    if (result == NULL) {
        ESP_LOGE("IMU", "Invalid *results arguments for filter");
        return ESP_ERR_INVALID_ARG;
    }

    if (ema_alpha < 0.0f || ema_alpha > 1.0f) {
        ESP_LOGE("IMU", "Invalid EMA alpha: %.2f", ema_alpha);
        return ESP_ERR_INVALID_STATE;
    }

    g_mov_avg_buffer[index] = new_value;
    index = (index + 1) % MOV_AVG_SIZE;

    // moving average
    float sum = 0.0f;
    for (size_t i = 0; i < MOV_AVG_SIZE; i++) {
        sum += g_mov_avg_buffer[i];
    }
    float moving_avg = sum / (float)MOV_AVG_SIZE;

    // exponential moving average
    if (!ema_initialized) {
        ema_value = moving_avg;
        ema_initialized = true;
    } else {
        ema_value = (ema_alpha * moving_avg) + ((1.0f - ema_alpha) * ema_value);
    }

    *result = ema_value - gravity_offset_get(); // subtract the gravity error to get the filtered value
    return ESP_OK;

}

static inline void reset_velocity_estimator(void)
{
    vel_estimator_initialized = false;
    prev_avg_az = 0.0f;
    prev_timestamp_ms = 0;
}

// Reads a fresh sample straight into payload and filters accel-z into
// payload->avg_az. Safe without locking: imu_task is the only task that ever
// touches payload, so there is no concurrent reader to see a partial update
// while the (slow, blocking) I2C transaction is in flight.
static esp_err_t preprocess_imu_data (lsm6dsox_handle_t *imu, imu_data_payload_t *payload) {

    esp_err_t err = read_imu_data(imu, payload);
    if (err != ESP_OK) {
        sensor_diag_record_error(TELEMETRY_SOURCE_IMU);
        ESP_LOGW("IMU", "Failed to read IMU data, retrying...");
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_INTERVAL_MS));
        return ESP_ERR_INVALID_STATE;
    }
    sensor_diag_record_read(TELEMETRY_SOURCE_IMU);

    // filtering the accel z axis data for detection
    float filtered_az = 0.0f;
    err = filter(payload->az, &filtered_az);
    if (err != ESP_OK) {
        ESP_LOGE("IMU", "Failed to filter accel z axis data");
        return err;
    }
    payload->avg_az = filtered_az;

    return ESP_OK;
}

// Raw accel-threshold check, door-independent - feeds predictors P_A and
// P_D_M (barometer_module.c) via baro_moving_event_queue.
static void handle_kick_detection(const imu_data_payload_t *payload)
{
    static bool notified_once = false;
    static bool last_notified_kick = false;

    if (fabsf(payload->avg_az) >= ACCEL_THRESHOLD) {
        above_threshold_count++;
    } else {
        above_threshold_count = 0;
    }

    bool accel_kick_active = (above_threshold_count > ACCEL_THRESHOLD_COUNT);

    if (!notified_once || accel_kick_active != last_notified_kick) {
        // Queued, not overwritten, so a rapid true/false/true sequence
        // can't lose its middle transition.
        if (baro_moving_event_queue != NULL) {
            if (xQueueSend(baro_moving_event_queue, &accel_kick_active, 0) != pdTRUE) {
                ESP_LOGW("IMU", "Baro moving-event queue full, dropping transition (kick=%d)", (int)accel_kick_active);
            }
        }
        last_notified_kick = accel_kick_active;
        notified_once = true;
    }
}

// Drains any pending door-state transition (non-blocking - tof_task posts
// rarely, and this must not stall the sample pipeline waiting for one), then
// uses the resulting arm state to gate motion detection and integrate
// velocity/altitude while movement is detected.
static void handle_door_state(imu_data_payload_t *payload)
{
    tof_state_t tof_door_state;
    if (xQueueReceive(s_door_state_queue, &tof_door_state, 0) == pdTRUE) {
        if (tof_door_state == DOOR_OPEN) {
            moving_detect_armed = false;
        } else if (tof_door_state == DOOR_CLOSED) {
            moving_detect_armed = true;
        }
        // DOOR_UNKNOWN: leave moving_detect_armed as-is.
    }

    if (moving_detect_armed && (above_threshold_count > 0)) {
        payload->moving = true;
    } else if (!moving_detect_armed) {
        payload->moving = false;
    }

    if (payload->moving) {
        // Integrate velocity/altitude only while movement is detected.
        float vz = payload->current_vz;
        if (calc_velocity_z(payload->avg_az, &vz) != ESP_OK) {
            vz = 0.0f;
        }
        payload->current_vz = vz;

        float altitude = payload->altitude;
        (void)calc_altitude(payload->current_vz, &altitude);
        payload->altitude = altitude;
    } else {
        // zero velocity update
        payload->current_vz = 0.0f;
        reset_velocity_estimator();
    }
}

static esp_err_t calc_velocity_z(float curr_avg_az, float *vz) {
    if (vz == NULL) {
        ESP_LOGE("IMU", "Invalid argument for calc_velocity_z");
        return ESP_ERR_INVALID_ARG;
    }

    const int64_t curr_timestamp_ms = telemetry_now_ms(); // Use the current system time for velocity calculation

    if (curr_timestamp_ms <= 0) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!vel_estimator_initialized) {
        prev_avg_az = curr_avg_az;
        prev_timestamp_ms = curr_timestamp_ms;
        vel_estimator_initialized = true;
        *vz = 0.0f;
        return ESP_OK;
    }

    if (curr_timestamp_ms <= prev_timestamp_ms) {
        return ESP_ERR_INVALID_STATE;
    }

    const float dt_s = (float)(curr_timestamp_ms - prev_timestamp_ms) / 1000.0f;
    const float avg_az_mps2 = 0.5f * (prev_avg_az + curr_avg_az) * mg_to_mps2;

    *vz += avg_az_mps2 * dt_s;

    prev_avg_az = curr_avg_az;
    prev_timestamp_ms = curr_timestamp_ms;

    return ESP_OK;
}

static esp_err_t calc_altitude(float vz, float *height) {
    if (height == NULL) {
        ESP_LOGE("IMU", "Invalid argument for calc_altitude");
        return ESP_ERR_INVALID_ARG;
    }

    const int64_t curr_timestamp_ms = telemetry_now_ms(); // Use the current system time for altitude calculation

    if (curr_timestamp_ms <= 0) {
        return ESP_ERR_INVALID_STATE;
    }

    static int64_t prev_timestamp_ms_altitude = 0;
    static float prev_height = 0.0f;

    if (prev_timestamp_ms_altitude == 0) {
        prev_timestamp_ms_altitude = curr_timestamp_ms;
        prev_height = *height;
        return ESP_OK;
    }

    if (curr_timestamp_ms <= prev_timestamp_ms_altitude) {
        return ESP_ERR_INVALID_STATE;
    }

    const float dt_s = (float)(curr_timestamp_ms - prev_timestamp_ms_altitude) / 1000.0f;

    *height = prev_height + vz * dt_s;

    prev_height = *height;
    prev_timestamp_ms_altitude = curr_timestamp_ms;

    return ESP_OK;
}

void imu_task(void *arg) {
    lsm6dsox_handle_t *imu = (lsm6dsox_handle_t *)arg;

    if (imu == NULL) {
        ESP_LOGE("IMU", "Invalid IMU handle, task stops");
        vTaskDelete(NULL);
        return;
    }

    // Persists across iterations (velocity/altitude integrate over time, and
    // telemetry publishes the running struct) but is only ever touched by
    // this task, so no locking is needed.
    imu_data_payload_t payload = {0};

    // Prime the moving-average buffer with real samples so filter() doesn't
    // start from an all-zero buffer and bias the first ~MOV_AVG_SIZE readings.
    int err_count = 0;
    for (int i = 0; i < MOV_AVG_SIZE; i++) {
        if (read_imu_data(imu, &payload) != ESP_OK) {
            ESP_LOGE("IMU", "Failed to read IMU data during mov avg buffer init");
            if (++err_count > 20) {
                ESP_LOGE("IMU", "Too many errors during moving average buffer initialization");
                vTaskDelete(NULL);
                return;
            }
            i--;
            continue;
        }
        g_mov_avg_buffer[i] = payload.az;
    }

    uint32_t seq = 0;

    while (1) {
        // 1. Acquire + preprocess raw sensor data
        if (preprocess_imu_data(imu, &payload) != ESP_OK) {
            ESP_LOGE("IMU", "Failed to preprocess IMU data");
            continue;
        }

        // 1b. Gravity calibration on the raw az, if one is requested
        handle_gravity_calibration(&payload);

        // 2. Kick detection: threshold check + baro notification
        handle_kick_detection(&payload);

        // 3. Door-state driven arming + velocity/altitude bookkeeping
        handle_door_state(&payload);

        // 4. Publish aggregated sample
        telemetry_enqueue(TELEMETRY_SOURCE_IMU, seq, &payload, sizeof(imu_data_payload_t));
        seq++;

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_INTERVAL_MS));
    }
}
