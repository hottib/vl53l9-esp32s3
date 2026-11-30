/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <stdbool.h>
#include <string.h>
#include <strings.h>

#include "cJSON.h"
#include "esp_log.h"

#include "tof_module.h"
#include "mqtt_internal.h"
#include "mqtt_cmd_tof.h"

static const char *TAG = MQTT_TAG;

// Accepted ranges of the tof commands. tof_module does not check the config,
// so every value must pass these checks before tof_set_config().
#define TOF_PERIOD_MS_MIN    1000
#define TOF_PERIOD_MS_MAX    5000
#define TOF_DISTANCE_MM_MIN  0
#define TOF_DISTANCE_MM_MAX  4000
// Number of Group B zones the door detection looks at (GROUP_SIZE in tof_module.c).
#define TOF_MAX_ZONES_MIN    0
#define TOF_MAX_ZONES_MAX    8

// Reads an integer command value within [min, max] into *out.
static bool get_int_in_range(const cJSON *entry, int min, int max, int *out)
{
	if (!cJSON_IsNumber(entry) || entry->valuedouble != (double)entry->valueint ||
			entry->valueint < min || entry->valueint > max) {
		ESP_LOGW(TAG, "Invalid command: tof '%s' needs an integer in %d..%d", entry->string, min, max);
		return false;
	}
	*out = entry->valueint;
	return true;
}

// Applies one {"<command>": <value>} pair of a tof message to cfg.
// Each value is range-checked here; "lower bound below upper bound" is checked
// in apply_tof_message() once all pairs are applied, because a message may
// move both bounds of a filter at once.
static bool apply_tof_pair(const cJSON *entry, tof_config_t *cfg)
{
	const char *cmd = entry->string;

	if (strcmp(cmd, "set_resolution") == 0) {
		if (cJSON_IsString(entry) && entry->valuestring != NULL && strcasecmp(entry->valuestring, "4x4") == 0) {
			cfg->resolution = VL53L8CX_RESOLUTION_4X4;
			return true;
		}
		ESP_LOGW(TAG, "Invalid command: tof 'set_resolution' supports only \"4x4\" for now");
		return false;
	}
	if (strcmp(cmd, "set_period_ms") == 0) {
		return get_int_in_range(entry, TOF_PERIOD_MS_MIN, TOF_PERIOD_MS_MAX, &cfg->period_ms);
	}
	if (strcmp(cmd, "filter1_lb") == 0) {
		return get_int_in_range(entry, TOF_DISTANCE_MM_MIN, TOF_DISTANCE_MM_MAX, &cfg->filter1_lb_mm);
	}
	if (strcmp(cmd, "filter1_ub") == 0) {
		return get_int_in_range(entry, TOF_DISTANCE_MM_MIN, TOF_DISTANCE_MM_MAX, &cfg->filter1_ub_mm);
	}
	if (strcmp(cmd, "filter2_lb") == 0) {
		return get_int_in_range(entry, TOF_DISTANCE_MM_MIN, TOF_DISTANCE_MM_MAX, &cfg->filter2_lb_mm);
	}
	if (strcmp(cmd, "filter2_ub") == 0) {
		return get_int_in_range(entry, TOF_DISTANCE_MM_MIN, TOF_DISTANCE_MM_MAX, &cfg->filter2_ub_mm);
	}
	if (strcmp(cmd, "max_zones_in_range1") == 0) {
		return get_int_in_range(entry, TOF_MAX_ZONES_MIN, TOF_MAX_ZONES_MAX, &cfg->max_zones_in_range1);
	}
	if (strcmp(cmd, "max_zones_in_range2") == 0) {
		return get_int_in_range(entry, TOF_MAX_ZONES_MIN, TOF_MAX_ZONES_MAX, &cfg->max_zones_in_range2);
	}
	ESP_LOGW(TAG, "Invalid command: unknown tof command '%s'", cmd);
	return false;
}

// Applies all pairs of a tof message. The settings are applied together, so
// a bound that would cross its partner rejects all settings of the message
// (counted once).
static void apply_tof_message(const cJSON *root)
{
	tof_config_t cfg;
	tof_get_config(&cfg);

	for (const cJSON *entry = root->child; entry != NULL; entry = entry->next) {
		if (!apply_tof_pair(entry, &cfg)) {
			mqtt_count_invalid_command();
		}
	}

	if (cfg.filter1_lb_mm < cfg.filter1_ub_mm && cfg.filter2_lb_mm < cfg.filter2_ub_mm) {
		tof_set_config(&cfg);
	} else {
		ESP_LOGW(TAG, "Invalid command: tof filter lower bound must be below its upper bound, settings not applied");
		mqtt_count_invalid_command();
	}
}

// Publishes the full ToF config, e.g.
// {"resolution":"4x4","period_ms":1000,"filter1_lb":20,
// "filter1_ub":4000,"filter2_lb":0,"filter2_ub":4000,"max_zones_in_range1":6,
// "max_zones_in_range2":6}.
// QoS 1, retained.
static void publish_tof_state(void)
{
	tof_config_t cfg;
	tof_get_config(&cfg);

	char json[256];
	int len = snprintf(json, sizeof(json),
			"{\"resolution\":\"%s\",\"period_ms\":%d,"
			"\"filter1_lb\":%d,\"filter1_ub\":%d,\"filter2_lb\":%d,\"filter2_ub\":%d,"
			"\"max_zones_in_range1\":%d,\"max_zones_in_range2\":%d}",
			(cfg.resolution == VL53L8CX_RESOLUTION_8X8) ? "8x8" : "4x4",
			cfg.period_ms,
			cfg.filter1_lb_mm, cfg.filter1_ub_mm,
			cfg.filter2_lb_mm, cfg.filter2_ub_mm,
			cfg.max_zones_in_range1, cfg.max_zones_in_range2);
	if (len < 0 || len >= (int)sizeof(json)) {
		ESP_LOGE(TAG, "ToF state response does not fit its buffer");
		return;
	}

	if (esp_mqtt_client_enqueue(mqtt_client(), MQTT_TOPIC_TOF_STATE, json, len, 1, 1, true) < 0) {
		mqtt_count_send_failure();
		ESP_LOGW(TAG, "ToF state response could not be queued");
	}
}

// Handles a message on MQTT_TOPIC_TOF and answers it on MQTT_TOPIC_TOF_STATE
// with the full resulting config - for every message, valid or not. An empty
// payload or "{}" changes nothing and works as a config query.
void mqtt_tof_handle_command(const esp_mqtt_event_handle_t event)
{
	if (event->current_data_offset != 0) {
		return;
	}

	if (event->total_data_len > 0) {
		cJSON *root = mqtt_parse_command_event(event);
		if (root != NULL) {
			apply_tof_message(root);
			cJSON_Delete(root);
		}
	}

	publish_tof_state();
}
