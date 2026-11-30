/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "esp_err.h"
#include "mqtt_client.h"

#include "telemetry.h"
#include "mqtt_payload.h"

#ifdef __cplusplus
extern "C" {
#endif

// Sets every source to the menuconfig boot default and creates the restore
// lock. Called once from mqtt_start_task(), before mqtt_task runs.
esp_err_t mqtt_sensors_init(void);

// Boot-time restore of the levels a previous run left retained on
// MQTT_TOPIC_SENSORS_STATE. Blocks until the broker is connected and the
// restore is done; called once by mqtt_task before it sends any telemetry.
void mqtt_sensors_restore(void);

// Current publishing level of a source.
payload_level_t mqtt_sensors_level(telemetry_source_t source);

// Handles a message on MQTT_TOPIC_SENSORS (a command).
void mqtt_sensors_handle_command(const esp_mqtt_event_handle_t event);

// Handles a message on MQTT_TOPIC_SENSORS_STATE (the retained state, only
// received during mqtt_sensors_restore()).
void mqtt_sensors_handle_restored_state(const esp_mqtt_event_handle_t event);

#ifdef __cplusplus
}
#endif
