/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "barometer_module.h"
#include <math.h>
#include <stdint.h>
#include "esp_log.h"
#include "tof_module.h"
#include "sensor_events.h"
#include "lumi_bsp.h"
#include "telemetry.h"
#include "floor_predictor_config.h"
#include "freertos/queue.h"


// Four floor/trip predictors (P, P_A, P_D, P_D_M) run off the same BME690
// readings and each other's intermediate results - see ../../../floor_predictor.md
// for what each one does and why. All write into distinct fields of
// baro_data_payload_t (telemetry_types.h), published together every tick.

#define P_PREDICTOR_ON          1
#define P_PREDICTOR_DEBUG       0
#define P_A_PREDICTOR_ON        1
#define P_A_PREDICTOR_DEBUG     0
#define P_D_PREDICTOR_ON        1
#define P_D_PREDICTOR_DEBUG     1
#define P_D_M_PREDICTOR_ON      1
#define P_D_M_PREDICTOR_DEBUG   1

#define FLOOR_UPDATE_LOG        0

static bme690_module_t *s_gas = NULL;
static bool g_accel_kick_active = false; // latest state drained from baro_moving_event_queue, door-independent

#define BARO_IDLE_ENQUEUE_MS 1000U

// Reference temperature for pressure2height() - shared by all predictors so
// their altitude estimates are directly comparable.
#define BARO_REFERENCE_TEMP_C 15.0f

baro_data_payload_t g_data_4_db = {0};

// Function Prototypes
static float pressure2height(float pressure_pa, float t0, float h0);
static esp_err_t calc_altitude(float *altitude_out);
static esp_err_t burst_read_pressure(size_t count, bme690_data_t *last_reading, float *avg_pressure_out);

// Door-state event handler only queues the value (see sensor_events.h) -
// calc_altitude() blocks on I2C and must never run in the shared event loop
// task. Own queue/subscription, independent of imu_module.c's (see
// barometer_module.h for baro_moving_event_queue, the IMU->baro channel).
#define DOOR_STATE_QUEUE_LEN 4
static QueueHandle_t s_door_state_queue = NULL;

#define BARO_MOVING_EVENT_QUEUE_LEN 8U
QueueHandle_t baro_moving_event_queue = NULL;

static void on_door_state_event(void *arg, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)arg;
    (void)base;
    (void)id;
    tof_state_t state = *(tof_state_t *)event_data;
    if (xQueueSend(s_door_state_queue, &state, 0) != pdTRUE) {
        ESP_LOGW("BARO", "Door-state queue full, dropping event (state=%d)", (int)state);
    }
}

esp_err_t baro_events_subscribe(void)
{
    if (s_door_state_queue == NULL) {
        s_door_state_queue = xQueueCreate(DOOR_STATE_QUEUE_LEN, sizeof(tof_state_t));
        if (s_door_state_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (baro_moving_event_queue == NULL) {
        baro_moving_event_queue = xQueueCreate(BARO_MOVING_EVENT_QUEUE_LEN, sizeof(bool));
        if (baro_moving_event_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    return esp_event_handler_register_with(g_sensor_event_loop, SENSOR_EVENTS,
                                            SENSOR_EVENT_DOOR_STATE_CHANGED,
                                            on_door_state_event, NULL);
}

#define PD_ALTITUDE_BURST_SAMPLES 5U // samples averaged per calc_altitude() call (P_D/P_D_M door snapshots)

/*******************************************************************************
 * Shared floor-estimator bookkeeping
 *
 * All four predictors turn an altitude delta into a floor step the same way:
 * round it to the nearest FLOOR_HEIGHT multiple, clip the running floor
 * number into [0, NUMBER_OF_FLOORS-1], and bump a trip counter whenever a
 * non-zero step was committed. Factored out once instead of four near-
 * identical copies.
 *******************************************************************************/
typedef struct {
    int current_floor;
    int trip_counter;
    int absolute_floor_estimation;
} floor_estimator_t;

static void floor_estimator_apply_delta(floor_estimator_t *est, float altitude_change, const char *tag,
                                         int *out_abs, int *out_clip, int *out_trip)
{
    int floor_steps = (int)roundf(altitude_change / FLOOR_HEIGHT);

    if (floor_steps != 0) {
        est->current_floor += floor_steps;
        est->absolute_floor_estimation += floor_steps;

        if (est->current_floor < 0) {
            est->current_floor = 0;
        }
        if (est->current_floor > (NUMBER_OF_FLOORS - 1)) {
            est->current_floor = NUMBER_OF_FLOORS - 1;
        }
        est->trip_counter++;
    }

    *out_abs = est->absolute_floor_estimation;
    *out_clip = est->current_floor;
    *out_trip = est->trip_counter;

    #if FLOOR_UPDATE_LOG
    ESP_LOGI("FLOOR", "[%s] Altitude delta: %.2f m -> floor step: %d, floor: %d, trip: %d, absolute floor: %d",
        tag, altitude_change, floor_steps, est->current_floor, est->trip_counter, est->absolute_floor_estimation);
    #endif
}

// Predictor 1 (P): pressure-only trend, no door/motion gating.
// See floor_predictor.md #1 for the state machine and design rationale.
#define P_TREND_BURST_SAMPLES 10U      // raw reads averaged into one ring-buffer sample
#define P_TREND_WINDOW_S 30U           // ring buffer capacity, ~1 sample/s
#define P_TREND_LOOKBACK_TICKS 3U      // baseline span for the per-tick UP/DOWN/STAT label
#define P_TREND_CONFIRM_TICKS 2U       // consecutive matching labels before a label is trusted
#define P_TREND_STEP_FRACTION 0.20f    // fraction of FLOOR_HEIGHT crossed over the lookback span that counts as real motion

typedef enum {
    P_TREND_DOWN = -1,
    P_TREND_STAT = 0,
    P_TREND_UP = 1,
} p_trend_label_t;

typedef enum {
    P_TREND_STATE_IDLE = 0,   // resting on a confirmed-stationary plateau
    P_TREND_STATE_MOVING = 1, // a confirmed UP/DOWN run is in progress
} p_trend_run_state_t;

static floor_estimator_t p_estimator = {0};

// Ring buffer of altitude samples, used as the lookback baseline below.
static float p_altitude_history[P_TREND_WINDOW_S] = {0};
static size_t p_history_index = 0;
static size_t p_history_count = 0;

static p_trend_label_t p_last_raw_label = P_TREND_STAT;
static uint32_t p_confirm_streak = 0;

static p_trend_run_state_t p_run_state = P_TREND_STATE_IDLE;
static p_trend_label_t p_move_direction = P_TREND_STAT;
static float p_baseline_altitude = 0.0f;   // most recent confirmed-stationary altitude ("before")
static float p_move_start_altitude = 0.0f; // baseline snapshotted when the current move began

// Shared by predictor P (vs. lookback sample) and predictor P_A (vs. kick
// reference altitude) - both classify an altitude span the same way.
static p_trend_label_t classify_altitude_trend(float span)
{
    float threshold = FLOOR_HEIGHT * P_TREND_STEP_FRACTION;
    if (span >= threshold) {
        return P_TREND_UP;
    }
    if (span <= -threshold) {
        return P_TREND_DOWN;
    }
    return P_TREND_STAT;
}

static void predictor_p_on_new_sample(float altitude)
{
    p_altitude_history[p_history_index] = altitude;
    size_t newest_index = p_history_index;
    p_history_index = (p_history_index + 1) % P_TREND_WINDOW_S;
    if (p_history_count < P_TREND_WINDOW_S) {
        p_history_count++;
    }

    if (p_history_count <= P_TREND_LOOKBACK_TICKS) {
        // Not enough history yet for a lookback baseline - seed the
        // stationary reference and wait for the buffer to fill.
        p_baseline_altitude = altitude;
        return;
    }

    size_t lookback_index = (newest_index + P_TREND_WINDOW_S - P_TREND_LOOKBACK_TICKS) % P_TREND_WINDOW_S;
    p_trend_label_t label = classify_altitude_trend(altitude - p_altitude_history[lookback_index]);
    g_data_4_db.p_trend = (int)label; // published every tick, confirmed or not

    if (label == p_last_raw_label) {
        p_confirm_streak++;
    } else {
        p_last_raw_label = label;
        p_confirm_streak = 1;
    }
    if (p_confirm_streak < P_TREND_CONFIRM_TICKS) {
        return; // not stable enough yet to act on
    }

    switch (p_run_state) {
        case P_TREND_STATE_IDLE:
            if (label == P_TREND_STAT) {
                p_baseline_altitude = altitude; // keep "before" reference fresh
            } else {
                p_move_start_altitude = p_baseline_altitude;
                p_move_direction = label;
                p_run_state = P_TREND_STATE_MOVING;
                #if P_PREDICTOR_DEBUG
                ESP_LOGI("BARO", "[P] Trend leg confirmed (%s) @ altitude: %f meters",
                         label == P_TREND_UP ? "up" : "down", p_move_start_altitude);
                #endif
            }
            break;

        case P_TREND_STATE_MOVING:
            if (label == P_TREND_STAT) {
                // Settled: commit the leg against the plateau that started it.
                floor_estimator_apply_delta(&p_estimator, altitude - p_move_start_altitude, "P",
                                             &g_data_4_db.p_pred_floor_abs,
                                             &g_data_4_db.p_pred_floor_clip,
                                             &g_data_4_db.p_pred_trip);
                p_baseline_altitude = altitude;
                p_run_state = P_TREND_STATE_IDLE;
            } else if (label != p_move_direction) {
                // Reversal with no rest in between: close the leg here, start the opposite one.
                floor_estimator_apply_delta(&p_estimator, altitude - p_move_start_altitude, "P",
                                             &g_data_4_db.p_pred_floor_abs,
                                             &g_data_4_db.p_pred_floor_clip,
                                             &g_data_4_db.p_pred_trip);
                p_move_start_altitude = altitude;
                p_move_direction = label;
            }
            // else: still moving the same direction, nothing to commit.
            break;
    }

    g_data_4_db.p_run_state = (int)p_run_state;
}

// Predictor 2 (P_A): pressure gated on raw accel-threshold kicks,
// direction/settle decided from the pressure trend. Door-independent -
// g_accel_kick_active is the raw threshold flag, unrelated to door state.
// See floor_predictor.md #2 for the state machine and design rationale.
//
// Split into two entry points so a tick that drains more than one queued
// transition (see baro_moving_event_queue) still only ages the settle window
// once, not once per event:
//   - predictor_pa_register_edge() - once per dequeued transition, detects
//     the rising edge and (re)arms the pending decision.
//   - predictor_pa_advance()       - once per baro_task tick, ages the
//     settle-window countdown and resolves it once it elapses.
#define P_A_TREND_DECISION_TICKS 3U // ticks to wait after a kick before deciding what it was (~3s)

typedef enum {
    P_A_STATE_IDLE = 0,   // resting on a confirmed-stationary plateau
    P_A_STATE_MOVING = 1, // a leg is in progress, direction set by the last resolved kick
} p_a_run_state_t;

static floor_estimator_t pa_estimator = {0};
static p_a_run_state_t pa_run_state = P_A_STATE_IDLE;
static p_trend_label_t pa_move_direction = P_TREND_STAT;
static float pa_baseline_altitude = 0.0f;       // last confirmed-stationary altitude ("before")
static float pa_move_start_altitude = 0.0f;     // baseline snapshotted when the current leg started

static bool pa_prev_accel_active = false;       // last-registered accel-threshold state, for edge detection
static bool pa_kick_pending = false;            // an accel kick happened, waiting on the settle window
static uint32_t pa_kick_ticks_left = 0;
static float pa_kick_reference_altitude = 0.0f; // altitude to compare the post-settle altitude against

static void predictor_pa_register_edge(bool accel_active, float altitude)
{
    if (pa_run_state == P_A_STATE_IDLE && !pa_kick_pending) {
        // Keep the "before" plateau fresh while resting, same as predictor P.
        pa_baseline_altitude = altitude;
    }

    if (accel_active && !pa_prev_accel_active) {
        // Rising edge: a new accel kick. (Re)arm the decision window - a
        // kick that lands while a previous one is still pending restarts the
        // settle window from here instead of queuing both.
        pa_kick_pending = true;
        pa_kick_ticks_left = P_A_TREND_DECISION_TICKS;
        pa_kick_reference_altitude = (pa_run_state == P_A_STATE_IDLE) ? pa_baseline_altitude : altitude;
    }
    pa_prev_accel_active = accel_active;
}

static void predictor_pa_advance(float altitude)
{
    if (!pa_kick_pending) {
        return;
    }
    if (pa_kick_ticks_left > 0) {
        pa_kick_ticks_left--;
        return;
    }

    // Settle window elapsed - decide what the kick was from the altitude
    // move since pa_kick_reference_altitude.
    p_trend_label_t label = classify_altitude_trend(altitude - pa_kick_reference_altitude);
    g_data_4_db.p_a_trend = (int)label;

    switch (pa_run_state) {
        case P_A_STATE_IDLE:
            if (label == P_TREND_STAT) {
                // Kick with no follow-through: noise, not a real launch.
                pa_baseline_altitude = altitude;
            } else {
                pa_move_start_altitude = pa_baseline_altitude;
                pa_move_direction = label;
                pa_run_state = P_A_STATE_MOVING;
                #if P_A_PREDICTOR_DEBUG
                ESP_LOGI("BARO", "[P_A] Leg started (%s) @ altitude: %f meters",
                         label == P_TREND_UP ? "up" : "down", pa_move_start_altitude);
                #endif
            }
            break;

        case P_A_STATE_MOVING:
            if (label == P_TREND_STAT) {
                // Braking kick confirmed settled: commit the leg.
                floor_estimator_apply_delta(&pa_estimator, altitude - pa_move_start_altitude, "P_A",
                                             &g_data_4_db.p_a_pred_floor_abs,
                                             &g_data_4_db.p_a_pred_floor_clip,
                                             &g_data_4_db.p_a_pred_trip);
                pa_baseline_altitude = altitude;
                pa_run_state = P_A_STATE_IDLE;
            } else if (label != pa_move_direction) {
                // Confirmed reversal with no rest in between: close out the
                // current leg at the kick point and start the opposite one.
                floor_estimator_apply_delta(&pa_estimator, pa_kick_reference_altitude - pa_move_start_altitude, "P_A",
                                             &g_data_4_db.p_a_pred_floor_abs,
                                             &g_data_4_db.p_a_pred_floor_clip,
                                             &g_data_4_db.p_a_pred_trip);
                pa_move_start_altitude = pa_kick_reference_altitude;
                pa_move_direction = label;
            }
            // else: still moving the same direction - the kick was noise mid-leg.
            break;
    }

    g_data_4_db.p_a_run_state = (int)pa_run_state;
    pa_kick_pending = false;
}

// Predictor 3 (P_D): brackets a delta between DOOR_CLOSED and the next
// DOOR_OPEN. Only predictor that accumulates relative_altitude.
// See floor_predictor.md #3 for the state machine and design rationale.
static floor_estimator_t pd_estimator = {0};
static float relative_altitude_estimation = 0.0f;

static void predictor_pd_apply_delta(float altitude_change)
{
    relative_altitude_estimation += altitude_change;
    g_data_4_db.relative_altitude = relative_altitude_estimation;

    floor_estimator_apply_delta(&pd_estimator, altitude_change, "P_D",
                                 &g_data_4_db.p_d_pred_floor_abs,
                                 &g_data_4_db.p_d_pred_floor_clip,
                                 &g_data_4_db.p_d_pred_trip);
}

// Predictor 4 (P_D_M): P_D's door bracketing, gated on P_A's accel-kick
// signal (g_accel_kick_active, not imu_module.c's `moving` - see
// floor_predictor.md #4 for why) so a door cycle with no confirmed motion
// is dropped instead of counted as a trip.
// See floor_predictor.md #4 for the state machine and design rationale.
static floor_estimator_t pdm_estimator = {0};

static void predictor_pdm_apply_delta(float altitude_change)
{
    floor_estimator_apply_delta(&pdm_estimator, altitude_change, "P_D_M",
                                 &g_data_4_db.p_d_m_pred_floor_abs,
                                 &g_data_4_db.p_d_m_pred_floor_clip,
                                 &g_data_4_db.p_d_m_pred_trip);
}

/*******************************************************************************
 * Main task
 *
 * Each ~1s tick: sample pressure, drive P and P_A (door-independent), read
 * the door-state queue once, then feed that door_status to P_D and P_D_M.
 * One telemetry_enqueue() at the end publishes every tick regardless of
 * door state, so P/P_A's output isn't gated on a door event.
 *******************************************************************************/
void baro_task(void *arg)
{
    (void)arg;

    float altitude_start = 0.0f;
    float altitude_stop = 0.0f;
    bool pd_started_calc = false;

    // Predictor 4 (P_D_M) arm/resolve state - see the P_D_M block below.
    bool pdm_waiting_for_motion = false;
    bool pdm_started_calc = false;
    float pdm_altitude_start = 0.0f;
    float pdm_altitude_stop = 0.0f;

    uint32_t seq = 0;

    for (;;) {
        /**********************************************************/
        /*********  Get Data: burst-read + averaging  ********/
        /**********************************************************/
        bme690_data_t data = {0};
        float pressure_filtered = 0.0f;
        if (burst_read_pressure(P_TREND_BURST_SAMPLES, &data, &pressure_filtered) != ESP_OK) {
            ESP_LOGE("BARO", "All %u burst reads failed, skipping this tick", (unsigned)P_TREND_BURST_SAMPLES);
            continue;
        }
        g_data_4_db.pressure_avg = pressure_filtered;
        g_data_4_db.pressure = data.pressure;
        g_data_4_db.temp = data.temperature;
        g_data_4_db.humidity = data.humidity;

        /**********************************************************/
        /*********  P_PREDICTOR: burst-read + trend update  ********/
        /**********************************************************/
        #if P_PREDICTOR_ON
        
        float current_altitude = pressure2height(pressure_filtered, BARO_REFERENCE_TEMP_C, 0.0f);
        predictor_p_on_new_sample(current_altitude);

        #endif
        /**********************************************************/
        /*********  P_A_PREDICTOR: ********************************/
        /**********************************************************/
        #if P_A_PREDICTOR_ON
        // Drain every queued transition (not just the latest) so a kick
        // entirely between two ticks still registers, then age the settle
        // window exactly once regardless of how many were drained.
        bool kick_event;
        while (xQueueReceive(baro_moving_event_queue, &kick_event, 0) == pdTRUE) {
            g_accel_kick_active = kick_event;
            predictor_pa_register_edge(kick_event, current_altitude);
        }
        predictor_pa_advance(current_altitude);

        #endif
        /****************************************************************/
        /*********  Door-state read: shared by P_D and P_D_M  ***********/
        /****************************************************************/
        // door_status is DOOR_UNKNOWN on any tick with no fresh event (see
        // sensor_events.h - tof_task only posts real transitions), so the
        // branches below fire exactly once per door cycle. The blocking
        // timeout also paces this loop when nothing else does.
        tof_state_t door_status = DOOR_UNKNOWN;
        BaseType_t event_received = xQueueReceive(
            s_door_state_queue,
            &door_status,
            pdMS_TO_TICKS(BARO_IDLE_ENQUEUE_MS));
        (void)event_received; // door_status is what matters below; the call itself drains the queue every tick

        /****************************************************************/
        /*********  P_D_PREDICTOR: CALC WHEN DOOR STATE CHANGES *********/
        /****************************************************************/
        #if P_D_PREDICTOR_ON

        if (door_status == DOOR_CLOSED) {
            if (calc_altitude(&altitude_start) == ESP_OK) {
                pd_started_calc = true;
                ESP_LOGI("BARO", "Received DOOR CLOSED @ absolute altitude: %f meters", altitude_start);
            } else {
                ESP_LOGE("BARO", "Failed to capture start altitude");
            }
        }

        if (door_status == DOOR_OPEN) {
            if (calc_altitude(&altitude_stop) == ESP_OK) {
                ESP_LOGI("BARO", "Received DOOR OPEN @ absolute altitude: %f meters", altitude_stop);

                if (pd_started_calc) {
                    predictor_pd_apply_delta(altitude_stop - altitude_start);
                    pd_started_calc = false;
                } else {
                    ESP_LOGW("BARO", "Stop event received before a valid start altitude");
                }
            } else {
                ESP_LOGE("BARO", "Failed to capture stop altitude");
            }
        }
        #endif

        /****************************************************************/
        /*********  P_D_M PREDICTOR: door-armed, accel-confirmed  *******/
        /****************************************************************/
        #if P_D_M_PREDICTOR_ON

        if (door_status == DOOR_CLOSED) {
            // Arm, but - unlike P_D - don't snapshot yet. Reset any
            // leftover state from a previous cycle first.
            pdm_waiting_for_motion = true;
            pdm_started_calc = false;
            #if P_D_M_PREDICTOR_DEBUG
            ESP_LOGI("BARO", "[P_D_M] Armed on DOOR CLOSED, waiting for motion");
            #endif
        }

        // Polled every tick (not just on the DOOR_CLOSED tick itself) so a
        // kick arriving any time later in the closed window is still caught.
        // g_accel_kick_active was just refreshed by the P_A block above.
        if (pdm_waiting_for_motion && g_accel_kick_active) {
            if (calc_altitude(&pdm_altitude_start) == ESP_OK) {
                pdm_started_calc = true;
                pdm_waiting_for_motion = false;
                #if P_D_M_PREDICTOR_DEBUG
                ESP_LOGI("BARO", "[P_D_M] Motion confirmed @ absolute altitude: %f meters", pdm_altitude_start);
                #endif
            } else {
                ESP_LOGE("BARO", "[P_D_M] Failed to capture start altitude");
            }
        }

        if (door_status == DOOR_OPEN) {
            if (pdm_started_calc) {
                if (calc_altitude(&pdm_altitude_stop) == ESP_OK) {
                    predictor_pdm_apply_delta(pdm_altitude_stop - pdm_altitude_start);
                } else {
                    ESP_LOGE("BARO", "[P_D_M] Failed to capture stop altitude");
                }
            } else if (pdm_waiting_for_motion) {
                // Armed for the whole closed window but never saw motion -
                // obstruction/false call, not a real trip. Drop silently.
                #if P_D_M_PREDICTOR_DEBUG
                ESP_LOGI("BARO", "[P_D_M] Door cycle with no motion detected, dropping (no trip)");
                #endif
            }
            pdm_waiting_for_motion = false;
            pdm_started_calc = false;
        }
        #endif

        // Single unconditional publish per tick - do not duplicate inside
        // the door-status branches above.
        telemetry_enqueue(TELEMETRY_SOURCE_BARO, seq++, &g_data_4_db, sizeof(g_data_4_db));
    }
}

esp_err_t bme690_init(i2c_master_bus_handle_t bus)
{
    //Init
    // Use highest sampling Oversampling rate and no filter because IIR is useless here.
    // Software Filtering is applied later without Infinite Impulse Response, only averaging a few samples to get stable altitude readings.
    esp_err_t err = bme690_module_init(bus, BME690_I2C_ADDR_LOW, &s_gas);
    if (err != ESP_OK) {
        ESP_LOGE("BME690", "Failed to initialize BME690 module: %s", esp_err_to_name(err));
        return err;
    }

    err = bme690_module_set_heater(s_gas, false, 0U, 0U);
    if (err != ESP_OK) {
        ESP_LOGE("BME690", "Failed to disable BME690 heater: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

static esp_err_t calc_altitude(float *altitude_out)
{
    if (altitude_out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    bme690_data_t data;
    float pressure_avg = 0.0f;
    esp_err_t err = burst_read_pressure(PD_ALTITUDE_BURST_SAMPLES, &data, &pressure_avg);
    if (err != ESP_OK) {
        ESP_LOGE("BME690", "Failed to sample pressure for altitude");
        return err;
    }

    *altitude_out = pressure2height(pressure_avg, BARO_REFERENCE_TEMP_C, 0.0f);

    g_data_4_db.pressure = data.pressure;
    g_data_4_db.temp = data.temperature;
    g_data_4_db.humidity = data.humidity;
    g_data_4_db.absolute_altitude = *altitude_out;

    return ESP_OK;
}

// Burst-reads `count` pressure samples, skipping failed/invalid (<=0 Pa)
// reads rather than retrying them - excluded, not treated as 0 Pa, so a
// dropped read can't skew the average. Fails only if every read failed.
// Shared by the main-loop tick sample and calc_altitude()'s door snapshots.
static esp_err_t burst_read_pressure(size_t count, bme690_data_t *last_reading, float *avg_pressure_out)
{
    float sum = 0.0f;
    size_t valid = 0;

    for (size_t i = 0; i < count; i++) {
        xSemaphoreTake(lumi_i2c1_mutex, portMAX_DELAY);
        esp_err_t err = bme690_module_read(s_gas, last_reading);
        xSemaphoreGive(lumi_i2c1_mutex);
        if (err == ESP_OK && last_reading->pressure > 0.0f) {
            sum += last_reading->pressure;
            valid++;
        }
    }

    if (valid == 0) {
        return ESP_FAIL;
    }
    *avg_pressure_out = sum / (float)valid;
    return ESP_OK;
}

// ISA troposphere barometric formula - see
// https://pages.hmc.edu/spjut/AdvRoc/BarometricAltitude.md.html
static float pressure2height(float pressure_pa, float t0, float h0)
{
    static const float p0 = 101325.0f;
    static const float l = 0.0065f;        // lapse rate magnitude, K/m
    static const float R = 8.3144598f;     // universal gas constant, J/(mol*K)
    static const float M = 0.0289644f;     // molar mass of air, kg/mol
    static const float g = 9.80665f;       // gravitational acceleration, m/s^2
    float t = t0 + 273.15f;                // °C -> K

    return h0 + (t / l) * (1.0f - powf(pressure_pa / p0, (R * l) / (M * g)));
}
