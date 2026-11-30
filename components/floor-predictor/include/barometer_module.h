/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "bme690_module.h"
#include "telemetry.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

esp_err_t bme690_init(i2c_master_bus_handle_t bus);

void baro_task(void *arg);

/**
 * @brief Creates the door-state and accel-kick-event queues and registers
 * this module's handler on SENSOR_EVENTS. Must be called once, before
 * imu_task/baro_task are created and before tof_task can post its first
 * event (see sensor_events.h) - imu_task pushes into baro_moving_event_queue
 * directly, so it must exist before imu_task's first push.
 */
esp_err_t baro_events_subscribe(void);

/**
 * @brief Queue of raw accel-threshold transitions (bool), pushed to by
 * imu_module.c's imu_task and drained once per baro_task tick, for
 * predictors P_A and P_D_M. Door-independent by design - reflects only
 * whether the accelerometer itself crossed its threshold, regardless of
 * door state. A queue rather than a polled flag so a brief accel kick that
 * starts and ends entirely between two baro_task ticks still survives to be
 * seen.
 */
extern QueueHandle_t baro_moving_event_queue;
