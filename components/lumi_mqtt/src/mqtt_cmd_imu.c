/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"

#include "imu_module.h"
#include "mqtt_internal.h"
#include "mqtt_cmd_imu.h"

static const char *TAG = MQTT_TAG;

static const char *cal_status_name(imu_cal_status_t status)
{
	switch (status) {
		case IMU_CAL_RUNNING: return "running";
		case IMU_CAL_DONE:    return "done";
		case IMU_CAL_FAILED:  return "failed";
		default:              return "none";
	}
}

// Publishes the IMU state, e.g. {"gravity_offset":1012.3,"calibration":"done"}.
// QoS 1, retained.
static void publish_imu_state(void)
{
	float offset_mg;
	imu_cal_status_t status;
	imu_get_gravity_calibration(&offset_mg, &status);

	char json[96];
	int len = snprintf(json, sizeof(json), "{\"gravity_offset\":%.1f,\"calibration\":\"%s\"}",
			offset_mg, cal_status_name(status));
	if (len < 0 || len >= (int)sizeof(json)) {
		ESP_LOGE(TAG, "IMU state response does not fit its buffer");
		return;
	}

	if (esp_mqtt_client_enqueue(mqtt_client(), MQTT_TOPIC_IMU_STATE, json, len, 1, 1, true) < 0) {
		mqtt_count_send_failure();
		ESP_LOGW(TAG, "IMU state response could not be queued");
	}
}

// Runs in imu_task once a calibration has finished; publishes the result.
// esp_mqtt_client_enqueue() is thread safe.
static void on_calibration_done(imu_cal_status_t status)
{
	(void)status;
	publish_imu_state();
}

// Applies one {"<command>": <value>} pair of an imu message. A retained
// calibrate_gravity is rejected: the broker would hand it over again after
// every connect and recalibrate at a random moment, maybe while moving.
static bool apply_imu_pair(const cJSON *entry, bool retained)
{
	const char *cmd = entry->string;

	if (strcmp(cmd, "calibrate_gravity") == 0) {
		if (!cJSON_IsTrue(entry)) {
			ESP_LOGW(TAG, "Invalid command: imu 'calibrate_gravity' needs true");
			return false;
		}
		if (retained) {
			ESP_LOGW(TAG, "Invalid command: imu 'calibrate_gravity' must not be retained, ignored");
			return false;
		}
		if (imu_start_gravity_calibration(on_calibration_done) == ESP_OK) {
			ESP_LOGI(TAG, "IMU gravity calibration requested");
		} else {
			ESP_LOGI(TAG, "IMU gravity calibration already running");
		}
		return true;
	}

	ESP_LOGW(TAG, "Invalid command: unknown imu command '%s'", cmd);
	return false;
}

// Handles a message on MQTT_TOPIC_IMU and answers it on MQTT_TOPIC_IMU_STATE
// with the IMU state - for every message, valid or not. An empty payload or
// "{}" changes nothing and works as a query. A started calibration is
// answered a second time when it has finished.
void mqtt_imu_handle_command(const esp_mqtt_event_handle_t event)
{
	if (event->current_data_offset != 0) {
		return;
	}

	if (event->total_data_len > 0) {
		cJSON *root = mqtt_parse_command_event(event);
		if (root != NULL) {
			for (const cJSON *entry = root->child; entry != NULL; entry = entry->next) {
				if (!apply_imu_pair(entry, event->retain)) {
					mqtt_count_invalid_command();
				}
			}
			cJSON_Delete(root);
		}
	}

	publish_imu_state();
}
