/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/*
toDo IMU
- SPI Interface testen
*/

#pragma once

#include <stdio.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lsm6dsox.h"
#include "tof_module.h"
#include "telemetry.h"
#include "lumi_bsp.h"


void imu_task(void *arg);

/**
 * @brief Creates the door-state event queue and registers this module's
 * handler on SENSOR_EVENTS. Must be called once, before imu_task is created
 * and before tof_task can post its first event (see sensor_events.h).
 */
esp_err_t imu_events_subscribe(void);

/*******************************************************************************
 * Gravity calibration (set via MQTT, see mqtt_commands.md "imu")
 *
 * The gravity offset is the raw accel-z value [mg] at rest; filter() subtracts
 * it from every sample. A calibration averages the raw az over
 * IMU_GRAVITY_CAL_DURATION_MS in imu_task and takes the mean as the new
 * offset. The offset is stored in NVS (namespace "imu") and survives a reboot.
 * The device must stand still while it runs.
 *******************************************************************************/
#define IMU_GRAVITY_CAL_DURATION_MS 5000

typedef enum {
    IMU_CAL_NONE = 0,  // no calibration since boot
    IMU_CAL_RUNNING,
    IMU_CAL_DONE,      // last calibration succeeded, offset updated
    IMU_CAL_FAILED,    // last calibration rejected, offset unchanged
} imu_cal_status_t;

/** @brief Called from imu_task when a calibration has finished (done or failed). */
typedef void (*imu_cal_done_cb_t)(imu_cal_status_t status);

/** @brief Loads the stored gravity offset from NVS. Call once after nvs_flash_init(). */
void imu_config_init(void);

/**
 * @brief Requests a gravity calibration; imu_task starts it with its next sample.
 * @param done_cb called from imu_task when it has finished, may be NULL.
 * @return ESP_ERR_INVALID_STATE if one is already running (it is not restarted).
 */
esp_err_t imu_start_gravity_calibration(imu_cal_done_cb_t done_cb);

/** @brief Current gravity offset [mg] and calibration status. */
void imu_get_gravity_calibration(float *offset_mg, imu_cal_status_t *status);