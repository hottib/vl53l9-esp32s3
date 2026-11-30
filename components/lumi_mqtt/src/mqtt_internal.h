/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

// Shared between the mqtt*.c files only; the rest of the firmware uses mqtt.h.

#include "cJSON.h"
#include "mqtt_client.h"

#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

// Log tag shared by all mqtt*.c files, so one log filter covers the module.
#define MQTT_TAG "mqtt_mod"

// Broker connection, set via 'idf.py menuconfig' -> "MVP Sensor Device
// Configuration" -> "MQTT / Cloud" (main/Kconfig.projbuild). The password
// only lives in the gitignored sdkconfig.
#define MQTT_URI       CONFIG_MVP_MQTT_URI
#define MQTT_CLIENT_ID CONFIG_MVP_MQTT_CLIENT_ID
#define MQTT_USERNAME  CONFIG_MVP_MQTT_USERNAME
#define MQTT_PASSWORD  CONFIG_MVP_MQTT_PASSWORD
#define MQTT_DEVICE_ID CONFIG_MVP_MQTT_DEVICE_ID

#define MQTT_TOPIC_BASE "elevators/" MQTT_DEVICE_ID "/telemetry"
// The topic commands arrive on; see mqtt_sensors_handle_command().
#define MQTT_TOPIC_SENSORS "elevators/" MQTT_DEVICE_ID "/sensors"
// Every command is answered with the resulting state of all sensors here, and
// the message is retained. After a reboot the device reads the retained state
// back to restore it (see mqtt_sensors_restore()); that is the only time it
// listens on this topic, so it never receives its own responses.
#define MQTT_TOPIC_SENSORS_STATE MQTT_TOPIC_SENSORS "/state"
// Config and debug commands for the ToF task (see mqtt_tof_handle_command());
// every message is answered with the full ToF config on MQTT_TOPIC_TOF_STATE.
#define MQTT_TOPIC_TOF "elevators/" MQTT_DEVICE_ID "/tof"
#define MQTT_TOPIC_TOF_STATE MQTT_TOPIC_TOF "/state"
// Commands for the IMU task, e.g. the gravity calibration (see
// mqtt_imu_handle_command()); answered on MQTT_TOPIC_IMU_STATE (retained).
#define MQTT_TOPIC_IMU "elevators/" MQTT_DEVICE_ID "/imu"
#define MQTT_TOPIC_IMU_STATE MQTT_TOPIC_IMU "/state"
// Device-wide commands (see mqtt_system_handle_command()), answered on
// MQTT_TOPIC_SYSTEM_STATE (not retained).
#define MQTT_TOPIC_SYSTEM "elevators/" MQTT_DEVICE_ID "/system"
#define MQTT_TOPIC_SYSTEM_STATE MQTT_TOPIC_SYSTEM "/state"
// Sign of life, published by mqtt_task every
// CONFIG_MVP_MQTT_HEARTBEAT_INTERVAL_MS while connected (QoS 0, not retained).
#define MQTT_TOPIC_HEARTBEAT "elevators/" MQTT_DEVICE_ID "/heartbeat"
// Retained connection status: {"online":true} on every connect, and the broker
// publishes the last will {"online":false} when the device drops off.
#define MQTT_TOPIC_STATUS "elevators/" MQTT_DEVICE_ID "/status"

// The client created by mqtt_task; NULL before that.
esp_mqtt_client_handle_t mqtt_client(void);

// Counters reported in the health telemetry.
void mqtt_count_send_failure(void);
void mqtt_count_invalid_command(void);

// Parses the payload of a command message into a flat JSON object. Returns
// NULL, after logging and counting it as an invalid command, if the payload
// is too large or not exactly one flat object. The caller frees the result
// with cJSON_Delete().
cJSON *mqtt_parse_command_event(const esp_mqtt_event_handle_t event);

#ifdef __cplusplus
}
#endif
