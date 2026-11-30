/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "tof_module.h"
#include "bus_diagnostics.h"
#include "sensor_events.h"
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "telemetry.h"
#include "lumi_bsp.h"
#include "nvs.h"
#include <inttypes.h>


//#define DEBUG_TOF
/*******************************************************************************
 * Zone groups for the 4x4 grid
 *
 * The 4x4 grid has 16 zones (0-15):
 *
 *   Group A (left 2 columns):  0, 1, 4, 5, 8, 9,  12, 13
 *   Group B (right 2 columns): 2, 3, 6, 7, 10, 11, 14, 15
 *
 *  Layout:
 *  Group B faces the door
 *   [ A  A  B  B ]
 *   [ A  A  B  B ]
 *   [ A  A  B  B ]
 *   [ A  A  B  B ]
 * toDO
 * Wann ist DOor State Unknown? 
 * 
 *******************************************************************************/
#define GROUP_SIZE 8
//static const int GROUP_CABINE_IDX[GROUP_SIZE] = { 0, 1, 4, 5, 8, 9,  12, 13};
static const int GROUP_DOOR_IDX[GROUP_SIZE] = {  2, 3, 6, 7, 10, 11, 14, 15};

/*******************************************************************************
 * ToF Logic Values
 *******************************************************************************/
#define MAX_ZONES_IN_RANGE 6  // default of tof_config_t.max_zones_in_range1/2, to be finetuned
static uint8_t s_valid_status_list[] = {5, 9, 10, 12, 13, 14}; // see sensor datasheet
static const char *TAG = "tof_task";
static tof_data_payload_t s_last_tof_data = {0};

/*******************************************************************************
 * Door-state event tracking
 *
 * tof_task deduplicates door_state itself and only posts SENSOR_EVENT_
 * DOOR_STATE_CHANGED on SENSOR_EVENTS when it actually changes, so every
 * subscriber (imu_task, baro_task, ...) receives real transitions only and
 * does not need to re-implement edge detection.
 *******************************************************************************/
static tof_state_t s_last_posted_door_state = DOOR_UNKNOWN;

/*******************************************************************************
 * Runtime configuration
 *
 * Written by the MQTT task (tof_set_config), read by tof_task once per frame.
 * Guarded by s_config_lock.
 *******************************************************************************/
#define TOF_NVS_NAMESPACE   "tof"
#define TOF_NVS_KEY_CONFIG  "cfg"

#define TOF_CONFIG_DEFAULT {                             .resolution    = VL53L8CX_RESOLUTION_4X4,            .period_ms     = 1000,                               .filter1_lb_mm = 20,                                 .filter1_ub_mm = 4000,                               .filter2_lb_mm = 0,                                  .filter2_ub_mm = 4000,                               .max_zones_in_range1 = MAX_ZONES_IN_RANGE,           .max_zones_in_range2 = MAX_ZONES_IN_RANGE,       }

// Sizes of the config blob stored by older firmware: V1 before the
// max_zones_in_range fields, V2 with only the first one. Such a blob is still
// loaded; the fields it lacks keep their defaults.
#define TOF_CONFIG_SIZE_V1 offsetof(tof_config_t, max_zones_in_range1)
#define TOF_CONFIG_SIZE_V2 offsetof(tof_config_t, max_zones_in_range2)

static tof_config_t s_config = TOF_CONFIG_DEFAULT;
static portMUX_TYPE s_config_lock = portMUX_INITIALIZER_UNLOCKED;

// Writes cfg to NVS.
static void config_store(const tof_config_t *cfg)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(TOF_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, TOF_NVS_KEY_CONFIG, cfg, sizeof(*cfg));
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Could not store config in NVS: %s", esp_err_to_name(err));
    }
}

void tof_config_init(void)
{
    tof_config_t cfg = TOF_CONFIG_DEFAULT;

    nvs_handle_t nvs;
    if (nvs_open(TOF_NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        tof_config_t stored;
        size_t len = sizeof(stored);
        esp_err_t err = nvs_get_blob(nvs, TOF_NVS_KEY_CONFIG, &stored, &len);
        if (err == ESP_OK && len == sizeof(stored)) {
            cfg = stored;
        } else if (err == ESP_OK && (len == TOF_CONFIG_SIZE_V1 || len == TOF_CONFIG_SIZE_V2)) {
            memcpy(&cfg, &stored, len);
        } else if (err != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(TAG, "Stored config has the wrong size, using defaults");
        }
        nvs_close(nvs);
    }

    taskENTER_CRITICAL(&s_config_lock);
    s_config = cfg;
    taskEXIT_CRITICAL(&s_config_lock);

    ESP_LOGI(TAG, "Config: period %d ms, filter1 %d-%d mm, filter2 %d-%d mm, max zones in range %d/%d",
             cfg.period_ms,
             cfg.filter1_lb_mm, cfg.filter1_ub_mm, cfg.filter2_lb_mm, cfg.filter2_ub_mm,
             cfg.max_zones_in_range1, cfg.max_zones_in_range2);
}

void tof_get_config(tof_config_t *out)
{
    taskENTER_CRITICAL(&s_config_lock);
    *out = s_config;
    taskEXIT_CRITICAL(&s_config_lock);
}

void tof_set_config(const tof_config_t *cfg)
{
    taskENTER_CRITICAL(&s_config_lock);
    bool changed = memcmp(&s_config, cfg, sizeof(*cfg)) != 0;
    s_config = *cfg;
    taskEXIT_CRITICAL(&s_config_lock);

    if (changed) {
        config_store(cfg);
    }
}

/*******************************************************************************
 * tof tasks
 *******************************************************************************/

 esp_err_t init_vl53l8cx_with_retry(i2c_master_bus_handle_t bus,
                                          gpio_num_t shutdown_pin,
                                          gpio_num_t interrupt_pin,
                                          vl53l8cx_module_t **out_tof)
{
    const int max_attempts = 3;

    // Give the sensor a short settle window before firmware upload.
    vTaskDelay(pdMS_TO_TICKS(50));

    for (int attempt = 1; attempt <= max_attempts; ++attempt) {
        esp_err_t err = vl53l8cx_module_init(bus, shutdown_pin, interrupt_pin, out_tof);
        if (err == ESP_OK) {
            return ESP_OK;
        }

        ESP_LOGW("MAIN", "VL53L8CX init attempt %d/%d failed: %s",
                 attempt,
                 max_attempts,
                 esp_err_to_name(err));

        if (attempt < max_attempts) {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    return ESP_FAIL;
}


static bool is_valid_target_status(uint8_t status) {
    for (size_t i = 0; i < sizeof(s_valid_status_list)/sizeof(s_valid_status_list[0]); i++) {
        if (status == s_valid_status_list[i]) {
            return true;
        }
    }
    return false;
}

static esp_err_t door_state_prediction(const VL53L8CX_ResultsData *tof_data, 
                                        tof_state_t *door_state,
                                        int lower_bound, 
                                        int upper_bound,
                                        int *filter_zones_counter,
                                        int max_zones_in_range)
{
    if (tof_data == NULL || door_state == NULL || filter_zones_counter == NULL) {
        if (door_state != NULL) {
            *door_state = DOOR_UNKNOWN;
        }
        return ESP_ERR_INVALID_ARG;
    }

    int zones_in_range = 0;
    for (int i = 0; i < GROUP_SIZE; i++) {
        // iterate through all targets of this Group B zone
        for (int t = 0; t < VL53L8CX_NB_TARGET_PER_ZONE; t++) {
            // check if status is valid
            if (is_valid_target_status(tof_data->target_status[GROUP_DOOR_IDX[i]*VL53L8CX_NB_TARGET_PER_ZONE + t])) {
                int distance = tof_data->distance_mm[GROUP_DOOR_IDX[i]*VL53L8CX_NB_TARGET_PER_ZONE + t];
                // Check if the distance is within the specified bounds
                //FIlter 1
                if (distance > lower_bound && distance < upper_bound) {
                    zones_in_range++;
                    break; // count each zone at most once
                }
            }
        }
    }
    *filter_zones_counter = zones_in_range;
    *door_state = (zones_in_range > max_zones_in_range) ? DOOR_CLOSED : DOOR_OPEN;

    return ESP_OK;
}

void tof_task(void *arg){
    vl53l8cx_module_t *tof = (vl53l8cx_module_t *)arg;
    uint32_t seq = 0;
    uint32_t no_frame_cycles = 0;
    const TickType_t no_frame_delay_ticks = pdMS_TO_TICKS(20);

    if (!tof) {
        printf("tof_task: invalid ToF handle, task stops\n");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "tof_task started");

    while(1){
        // One consistent snapshot of the config per frame
        tof_config_t cfg;
        tof_get_config(&cfg);

        // Take the mutex / block light sensor before accessing the I2C bus
        const VL53L8CX_ResultsData *tof_data = NULL;
        xSemaphoreTake(lumi_i2c0_mutex, portMAX_DELAY);
        bool data_ready = vl53l8cx_module_data_ready(tof);
        if (data_ready) {
            esp_err_t err = vl53l8cx_module_get_results_view(tof, &tof_data);
            if (err != ESP_OK || tof_data == NULL) {
                ESP_LOGD(TAG, "tof_task: get results failed, err=%d", err);
                if (err != ESP_OK) {
                    bus_diag_i2c_error(0, err, "vl53l8cx_module_get_results_view");
                }
                tof_data = NULL;
            }
        }
        xSemaphoreGive(lumi_i2c0_mutex);

        if (tof_data == NULL) {
            no_frame_cycles++;
            if (no_frame_cycles % 400 == 0) {
                ESP_LOGW(TAG, "No ToF frame yet (data_ready=%d, cycles=%lu)",
                         (int)data_ready, (unsigned long)no_frame_cycles);
            }
            vTaskDelay(no_frame_delay_ticks > 0 ? no_frame_delay_ticks : 1);
            continue;
        }
        no_frame_cycles = 0;
        
        // Process the ToF data and determine the door state
        tof_data_payload_t data_for_db = {0};
        memcpy(data_for_db.distance_mm, tof_data->distance_mm, sizeof(data_for_db.distance_mm));
        memcpy(data_for_db.target_status, tof_data->target_status, sizeof(data_for_db.target_status));
        for (size_t idx = 0; idx < (size_t)(VL53L8CX_RESOLUTION_4X4 * VL53L8CX_NB_TARGET_PER_ZONE); idx++) {
            uint16_t sigma = tof_data->range_sigma_mm[idx];
            data_for_db.std_div[idx] = (uint8_t)((sigma > UINT8_MAX) ? UINT8_MAX : sigma);
        }

        
        ESP_ERROR_CHECK_WITHOUT_ABORT(door_state_prediction(tof_data, 
                                                            &data_for_db.door_state,
                                                            cfg.filter1_lb_mm, 
                                                            cfg.filter1_ub_mm,
                                                            &data_for_db.filt1_count,
                                                            cfg.max_zones_in_range1));
        
        ESP_ERROR_CHECK_WITHOUT_ABORT(door_state_prediction(tof_data,
                                                            &data_for_db.door_state2,
                                                            cfg.filter2_lb_mm,
                                                            cfg.filter2_ub_mm,
                                                            &data_for_db.filt2_count,
                                                            cfg.max_zones_in_range2));

        // enqueue data for telemetry
        if (telemetry_enqueue(TELEMETRY_SOURCE_TOF, seq++, &data_for_db, sizeof(data_for_db)) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to enqueue TOF payload (%u bytes)", (unsigned)sizeof(data_for_db));
        }

        // Only post on a real transition - subscribers rely on every posted
        s_last_tof_data = data_for_db;
        if (data_for_db.door_state != s_last_posted_door_state) {
            s_last_posted_door_state = data_for_db.door_state;
            esp_err_t post_err = esp_event_post_to(g_sensor_event_loop, SENSOR_EVENTS,
                                                    SENSOR_EVENT_DOOR_STATE_CHANGED,
                                                    &data_for_db.door_state,
                                                    sizeof(data_for_db.door_state),
                                                    pdMS_TO_TICKS(50));
            if (post_err != ESP_OK) {
                ESP_LOGW(TAG, "Failed to post door-state event: %s", esp_err_to_name(post_err));
            }
        }
        // Sampling period
        vTaskDelay(pdMS_TO_TICKS(cfg.period_ms));
    }
}

void tof_debug_motion_task(void *arg)
{
 //DEBUG TASK FOR USING ATOMIC14 online PLotter
 vl53l8cx_module_t *tof = (vl53l8cx_module_t *)arg;
    printf("#z00, z01, z02, z03, z04, z05, z06, z07, z08, z09, z10, z11, z12, z13, z14, z15\n");
    for (;;) {
            
            if (vl53l8cx_module_data_ready(tof)) {

                // Take the mutex / block light sensor before accessing the I2C bus 
                xSemaphoreTake(lumi_i2c0_mutex, portMAX_DELAY);
                const VL53L8CX_ResultsData *tof_data = NULL;
                esp_err_t err = vl53l8cx_module_get_results_view(tof, &tof_data);
                xSemaphoreGive(lumi_i2c0_mutex);
                //printf("nb zones %d\n", tof_data.nb_zones);
                if (err != ESP_OK || tof_data == NULL) {
                    continue;
                }
            }
            printf("#z00,z01,z02,z03,z04,z05,z06,z07,z08,z09,z10,z11,z12,z13,z14,z15\n");

for (;;) {
    if (!vl53l8cx_module_data_ready(tof)) {
        vTaskDelay(pdMS_TO_TICKS(5));
        continue;
    }

    const VL53L8CX_ResultsData *tof_data = NULL;

    xSemaphoreTake(lumi_i2c0_mutex, portMAX_DELAY);
    esp_err_t err = vl53l8cx_module_get_results_view(tof, &tof_data);
    xSemaphoreGive(lumi_i2c0_mutex);

    if (err != ESP_OK || tof_data == NULL) {
        vTaskDelay(pdMS_TO_TICKS(5));
        continue;
    }

        printf("%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n",
            tof_data->motion_indicator.motion[0],
            tof_data->motion_indicator.motion[1],
            tof_data->motion_indicator.motion[2],
            tof_data->motion_indicator.motion[3],
            tof_data->motion_indicator.motion[4],
            tof_data->motion_indicator.motion[5],
            tof_data->motion_indicator.motion[6],
            tof_data->motion_indicator.motion[7],
            tof_data->motion_indicator.motion[8],
            tof_data->motion_indicator.motion[9],
            tof_data->motion_indicator.motion[10],
            tof_data->motion_indicator.motion[11],
            tof_data->motion_indicator.motion[12],
            tof_data->motion_indicator.motion[13],
            tof_data->motion_indicator.motion[14],
            tof_data->motion_indicator.motion[15]);

            
        }
    }
}

void tof_debug_task(void *arg)
{
    vl53l8cx_module_t *tof = (vl53l8cx_module_t *)arg;

    if (!tof) {
        printf("tof_task: invalid ToF handle, task stops\n");
        vTaskDelete(NULL);
        return;
    }
    int frame_count = 0;
    for (;;) {
        
        if (vl53l8cx_module_data_ready(tof)) {

            // Take the mutex / block light sensor before accessing the I2C bus 
            xSemaphoreTake(lumi_i2c0_mutex, portMAX_DELAY);
            const VL53L8CX_ResultsData *tof_data = NULL;
            esp_err_t err = vl53l8cx_module_get_results_view(tof, &tof_data);
            xSemaphoreGive(lumi_i2c0_mutex);
            //printf("nb zones %d\n", tof_data.nb_zones);
            if (err != ESP_OK || tof_data == NULL) {
                continue;
            }
            

            // only print every 10th frame
            
            if (frame_count % 1 == 0) {
                const int matrix_length = 4; // 4x4 resolution
                const int cell_width = 24;
                const int lines_per_cell = (int)VL53L8CX_NB_TARGET_PER_ZONE + 1; // header + targets

                printf("\n======================= TOF 4x4 MATRIX =======================\n");

                for (int row = 0; row < matrix_length; row++) {
                    for (int line = 0; line < lines_per_cell; line++) {
                        for (int col = 0; col < matrix_length; col++) {
                            const int zone = row * matrix_length + col;
                            uint8_t detected = tof_data->nb_target_detected[zone];
                            char cell[64];

                            if (detected > VL53L8CX_NB_TARGET_PER_ZONE) {
                                detected = VL53L8CX_NB_TARGET_PER_ZONE;
                            }

                            if (line == 0) {
                                snprintf(cell, sizeof(cell), "z%02d | n=%u", zone, (unsigned)detected);
                            } else {
                                // Only show targets with status 5 (range valid)
                                const uint8_t t = (uint8_t)(line - 1);
                                const uint8_t idx = (uint8_t)(zone * VL53L8CX_NB_TARGET_PER_ZONE + t);
                                if (t < detected && tof_data->target_status[idx] == 5) {
                                    snprintf(cell, sizeof(cell), "t%u d=%4d",
                                             (unsigned)t,
                                             (int)tof_data->distance_mm[idx]);
                                } else {
                                    snprintf(cell, sizeof(cell), "t%u --", (unsigned)t);
                                }
                            }

                            printf("| %-*s ", cell_width, cell);
                        }
                        printf("|\n");
                    }

                    for (int col = 0; col < matrix_length; col++) {
                        (void)col;
                        printf("+-%.*s-", cell_width, "----------------------------");
                    }
                    printf("+\n");
                }

                printf("===============================================================\n");
            }
            frame_count++;
        }
    }
}
