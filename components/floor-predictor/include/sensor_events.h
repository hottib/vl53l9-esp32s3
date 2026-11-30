/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "esp_event.h"
#include "esp_err.h"

/*******************************************************************************
 * Shared event bus for cross-module sensor coordination (currently: door
 * state; reserved for future floor-estimator inputs such as IMU motion or an
 * external barometer reference once those estimators are implemented).
 *
 * Runs on its own dedicated event loop/task rather than the ESP-IDF default
 * loop, so app-internal sensor event traffic never competes with system
 * events (WiFi/IP) for queue space, and its queue depth/priority can be
 * tuned independently.
 *******************************************************************************/
ESP_EVENT_DECLARE_BASE(SENSOR_EVENTS);

typedef enum {
    /**
     * Posted by tof_task whenever the door state actually changes (not on
     * every sample - tof_task deduplicates before posting).
     * event_data: a single tof_state_t value, passed by value.
     */
    SENSOR_EVENT_DOOR_STATE_CHANGED,
} sensor_event_id_t;

/**
 * @brief Creates the dedicated sensor event loop.
 *
 * Must be called once during startup, before any module posts to or
 * registers a handler on SENSOR_EVENTS.
 */
esp_err_t sensor_events_init(void);

/** Handle of the sensor event loop, valid after sensor_events_init(). */
extern esp_event_loop_handle_t g_sensor_event_loop;
