/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/*
toDO VL53L8CX:
- could be improved: vl53l8cx_set_VHV_repeat_count()
- Do we need Interrupt? Interrupt Pin not working right now: No using Polling as Fallback
- SPI_I2C_N: COuld be used for sensor reset - decicde if needed?
*/

#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include "vl53l8cx_module.h"
#include "esp_err.h"
#include <time.h>
#include "telemetry.h"



/*******************************************************************************
 * Door state is published on SENSOR_EVENTS / SENSOR_EVENT_DOOR_STATE_CHANGED
 * (see sensor_events.h) instead of direct task notifications - subscribe via
 * imu_events_subscribe() / baro_events_subscribe().
 *******************************************************************************/


/*******************************************************************************
 * Public API
 *******************************************************************************/
/**
 * @brief FreeRTOS task for debugging and development.
 */
void tof_debug_task(void *arg);
void tof_debug_motion_task(void *arg);

/**
 * @brief initializes the VL53L8CX sensor and retries on failure.
 */
esp_err_t init_vl53l8cx_with_retry(i2c_master_bus_handle_t bus,
                                          gpio_num_t shutdown_pin,
                                          gpio_num_t interrupt_pin,
                                          vl53l8cx_module_t **out_tof);

/**
 * @brief FreeRTOS task that processes ToF data and determines door state.
 */
void tof_task(void *arg);

/*******************************************************************************
 * Runtime configuration (set via MQTT, see mqtt_commands.md "tof")
 *
 * The config is stored in NVS (namespace "tof") and survives a reboot.
 * tof_task takes a snapshot once per frame, so a
 * change applies from the next frame on. This module does not validate the
 * values: the caller (the MQTT command handler in components/mqtt-link/src/mqtt_cmd_tof.c) does.
 *******************************************************************************/
typedef struct {
    int resolution;     // VL53L8CX_RESOLUTION_4X4 (16); 8x8 is not supported yet
    int period_ms;      // sampling period of tof_task
    int filter1_lb_mm;  // door detection window: a zone counts if a valid target
    int filter1_ub_mm;  // lies strictly between lb and ub
    int filter2_lb_mm;  // stored and reported, not used by the door logic yet
    int filter2_ub_mm;
    int max_zones_in_range1; // door is CLOSED when more Group B zones than this
                             // have a target in the filter1 window (0..8)
    int max_zones_in_range2; // the same for the filter2 window (door_state2)
} tof_config_t;

/**
 * @brief Loads the config from NVS, or the defaults if none is stored.
 *        Call once after nvs_flash_init() and before MQTT or tof_task start.
 */
void tof_config_init(void);

/** @brief Copies the current config. */
void tof_get_config(tof_config_t *out);

/** @brief Applies a complete, already validated config and stores it in NVS. */
void tof_set_config(const tof_config_t *cfg);


