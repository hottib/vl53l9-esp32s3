/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <stdbool.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "mqtt_internal.h"
#include "mqtt_cmd_system.h"

static const char *TAG = MQTT_TAG;

// Time between accepting a reboot and esp_restart(), so the PUBACK, the
// answer on MQTT_TOPIC_SYSTEM_STATE and the log line still go out.
#define REBOOT_DELAY_US (1000 * 1000)

static esp_timer_handle_t s_reboot_timer;

static void reboot_timer_cb(void *arg)
{
	(void)arg;
	ESP_LOGW(TAG, "Rebooting on MQTT command");
	esp_restart();
}

// Arms the one-shot reboot timer. Returns false if it could not be armed.
// A second reboot command while one is pending changes nothing.
static bool schedule_reboot(void)
{
	if (s_reboot_timer == NULL) {
		const esp_timer_create_args_t args = {
			.callback = reboot_timer_cb,
			.name = "mqtt_reboot",
		};
		if (esp_timer_create(&args, &s_reboot_timer) != ESP_OK) {
			ESP_LOGE(TAG, "Could not create the reboot timer");
			return false;
		}
	}
	if (esp_timer_is_active(s_reboot_timer)) {
		return true;
	}
	return esp_timer_start_once(s_reboot_timer, REBOOT_DELAY_US) == ESP_OK;
}

// Applies one {"<command>": <value>} pair of a system message.
static bool apply_system_pair(const cJSON *entry, bool *reboot)
{
	const char *cmd = entry->string;

	if (strcmp(cmd, "reboot") == 0) {
		if (!cJSON_IsTrue(entry)) {
			ESP_LOGW(TAG, "Invalid command: system 'reboot' needs true");
			return false;
		}
		*reboot = true;
		return true;
	}

	ESP_LOGW(TAG, "Invalid command: unknown system command '%s'", cmd);
	return false;
}

// Publishes {"rebooting":true|false}. QoS 1, not retained: the answer only
// describes this one message, a later subscriber must not see it.
static void publish_system_state(bool rebooting)
{
	const char *json = rebooting ? "{\"rebooting\":true}" : "{\"rebooting\":false}";
	if (esp_mqtt_client_enqueue(mqtt_client(), MQTT_TOPIC_SYSTEM_STATE, json, 0, 1, 0, true) < 0) {
		mqtt_count_send_failure();
		ESP_LOGW(TAG, "System state response could not be queued");
	}
}

// Handles a message on MQTT_TOPIC_SYSTEM and answers it on
// MQTT_TOPIC_SYSTEM_STATE - for every message, valid or not. A retained
// message is ignored: the broker would hand it over again after every
// connect, and {"reboot":true} would then reboot the device in a loop.
void mqtt_system_handle_command(const esp_mqtt_event_handle_t event)
{
	if (event->current_data_offset != 0) {
		return;
	}

	if (event->retain) {
		ESP_LOGW(TAG, "Invalid command: system commands must not be retained, ignored");
		mqtt_count_invalid_command();
		publish_system_state(false);
		return;
	}

	bool reboot = false;
	if (event->total_data_len > 0) {
		cJSON *root = mqtt_parse_command_event(event);
		if (root != NULL) {
			for (const cJSON *entry = root->child; entry != NULL; entry = entry->next) {
				if (!apply_system_pair(entry, &reboot)) {
					mqtt_count_invalid_command();
				}
			}
			cJSON_Delete(root);
		}
	}

	const bool rebooting = reboot && schedule_reboot();
	publish_system_state(rebooting);
}
