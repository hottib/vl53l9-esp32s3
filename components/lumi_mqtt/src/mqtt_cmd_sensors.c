/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "cJSON.h"
#include "esp_log.h"

#include "lumi_mqtt.h"
#include "mqtt_internal.h"
#include "mqtt_cmd_sensors.h"

// How long to wait for the retained state after subscribing to it. The broker
// delivers it right behind the SUBACK; if none exists (first boot, or cleared)
// nothing ever arrives, so this is also how long "no state" takes to detect.
#define MQTT_RESTORE_TIMEOUT_MS 2000

static const char *TAG = MQTT_TAG;

// Level names as written in commands, logs and the state response, indexed by
// payload_level_t.
static const char *const s_level_names[] = {"full", "compact", "off"};

// Sensor keys accepted in a command, and the telemetry source each one drives.
static const struct {
	const char *key;
	telemetry_source_t source;
} s_sensor_keys[] = {
	{"tof",    TELEMETRY_SOURCE_TOF},
	{"imu",    TELEMETRY_SOURCE_IMU},
	{"light",  TELEMETRY_SOURCE_LIGHT},
	{"baro",   TELEMETRY_SOURCE_BARO},
	{"radar",  TELEMETRY_SOURCE_RADAR},
	{"health", TELEMETRY_SOURCE_HEALTH},
};

static volatile uint8_t s_payload_level[TELEMETRY_SOURCE_COUNT];

// Boot-time state restore. The retained state arrives on the MQTT event task
// while mqtt_sensors_restore() waits on mqtt_task, so the two flags are only
// touched under s_restore_lock. s_restore_done wakes mqtt_task early.
static SemaphoreHandle_t s_restore_lock;
static SemaphoreHandle_t s_restore_done;
static bool s_restoring;
static bool s_restored;

// Applies the menuconfig-selected boot default (MVP_MQTT_PAYLOAD_DEFAULT_COMPACT)
// to every source. "full"/"compact" commands on the sensors topic still
// override this per-source afterwards.
static void payload_level_init(void)
{
#ifdef CONFIG_MVP_MQTT_PAYLOAD_DEFAULT_COMPACT
	const uint8_t default_level = PAYLOAD_LEVEL_COMPACT;
#else
	const uint8_t default_level = PAYLOAD_LEVEL_FULL;
#endif
	for (size_t i = 0; i < TELEMETRY_SOURCE_COUNT; i++) {
		s_payload_level[i] = default_level;
	}
}

// Applies one {"<sensor>": "<command>"} pair by setting that sensor's
// publishing level. The newest command always wins, so a sensor that was
// turned "off" is resumed by sending it "compact" or "full".
// Returns false (after logging) if the pair is not a valid command.
static bool apply_sensor_command(const char *sensor, const cJSON *command)
{
	const size_t key_count = sizeof(s_sensor_keys) / sizeof(s_sensor_keys[0]);

	size_t key = 0;
	while (key < key_count && strcmp(sensor, s_sensor_keys[key].key) != 0) {
		key++;
	}
	if (key == key_count) {
		ESP_LOGW(TAG, "Invalid command: unknown sensor '%s'", sensor);
		return false;
	}
	if (!cJSON_IsString(command) || command->valuestring == NULL) {
		ESP_LOGW(TAG, "Invalid command: sensor '%s' needs a string command", sensor);
		return false;
	}

	const char *cmd = command->valuestring;
	payload_level_t level;
	if (strcasecmp(cmd, "off") == 0) {
		level = PAYLOAD_LEVEL_OFF;
	} else if (strcasecmp(cmd, "compact") == 0) {
		level = PAYLOAD_LEVEL_COMPACT;
	} else if (strcasecmp(cmd, "full") == 0) {
		level = PAYLOAD_LEVEL_FULL;
	} else {
		ESP_LOGW(TAG, "Invalid command: sensor '%s' has unknown command '%s'", sensor, cmd);
		return false;
	}

	s_payload_level[s_sensor_keys[key].source] = (uint8_t)level;
	ESP_LOGI(TAG, "Sensor '%s' -> %s", sensor, s_level_names[level]);
	return true;
}

// Publishes the current level of every sensor as one flat JSON object, e.g.
// {"tof":"full","imu":"full","light":"full","baro":"compact","radar":"off",
// "health":"full"}. Rejected pairs leave their sensor unchanged, so the
// sender always sees the state that actually resulted from its command. The
// message is retained, so the broker always holds the latest state: a late
// subscriber sees it, and this device reads it back after a reboot.
static void publish_sensor_state(void)
{
	cJSON *state = cJSON_CreateObject();
	if (state == NULL) {
		ESP_LOGE(TAG, "State response: out of memory");
		return;
	}
	for (size_t i = 0; i < sizeof(s_sensor_keys) / sizeof(s_sensor_keys[0]); i++) {
		const char *level = s_level_names[s_payload_level[s_sensor_keys[i].source]];
		if (cJSON_AddStringToObject(state, s_sensor_keys[i].key, level) == NULL) {
			ESP_LOGE(TAG, "State response: out of memory");
			cJSON_Delete(state);
			return;
		}
	}

	char *json = cJSON_PrintUnformatted(state);
	cJSON_Delete(state);
	if (json == NULL) {
		ESP_LOGE(TAG, "State response: out of memory");
		return;
	}

	// enqueue() stores a copy and sends from the MQTT task, so it is safe to
	// call from the event handler and to free the buffer right afterwards.
	if (esp_mqtt_client_enqueue(mqtt_client(), MQTT_TOPIC_SENSORS_STATE, json, 0, 1, 1, true) < 0) {
		mqtt_count_send_failure();
		ESP_LOGW(TAG, "State response could not be queued");
	}
	cJSON_free(json);
}

// Applies one message on MQTT_TOPIC_SENSORS: a JSON object mapping sensors to
// commands, e.g. {"tof": "full", "radar": "compact", "imu": "off"}. Valid
// pairs are applied; every invalid pair, or a payload that is not a usable
// object at all, is logged and counted as an invalid command.
static void apply_sensors_message(const esp_mqtt_event_handle_t event)
{
	cJSON *root = mqtt_parse_command_event(event);
	if (root == NULL) {
		return;
	}

	for (const cJSON *entry = root->child; entry != NULL; entry = entry->next) {
		if (!apply_sensor_command(entry->string, entry)) {
			mqtt_count_invalid_command();
		}
	}
	cJSON_Delete(root);
}

// Handles a message on MQTT_TOPIC_SENSORS and answers it on
// MQTT_TOPIC_SENSORS_STATE with the resulting state of all sensors - for every
// message, valid or not, so the sender always gets an acknowledgement. An
// empty object "{}" changes nothing and therefore works as a state query.
void mqtt_sensors_handle_command(const esp_mqtt_event_handle_t event)
{
	if (event->current_data_offset != 0) {
		// Continuation fragment of a chunked payload. Only the first fragment
		// is judged and answered - an oversized payload was counted there.
		return;
	}
	
	apply_sensors_message(event);

	publish_sensor_state();
}

// Handles a message on MQTT_TOPIC_SENSORS_STATE. The device only subscribes
// to that topic inside mqtt_sensors_restore(), so this is the state a
// previous run left retained. It is a flat sensor -> level object, i.e. a
// valid command, and goes through the same validation; a corrupt one is
// logged and counted like a bad command and is corrected by the state that
// mqtt_sensors_restore() publishes afterwards. Only the first message counts.
void mqtt_sensors_handle_restored_state(const esp_mqtt_event_handle_t event)
{
	if (event->current_data_offset != 0) {
		return;
	}

	xSemaphoreTake(s_restore_lock, portMAX_DELAY);
	if (s_restoring && !s_restored) {
		ESP_LOGI(TAG, "Restoring sensor state from %s", MQTT_TOPIC_SENSORS_STATE);
		apply_sensors_message(event);
		s_restored = true;
		xSemaphoreGive(s_restore_done);
	}
	xSemaphoreGive(s_restore_lock);
}

// Boot-time restore: reads the state a previous run left retained on
// MQTT_TOPIC_SENSORS_STATE, applies it, and answers on that same topic with
// the resulting state. It runs before any telemetry is sent, so a sensor that
// was "off" stays silent from the very first message. If no state is retained
// (first boot, or cleared) the defaults from payload_level_init() stay in
// place and are published as the initial state.
void mqtt_sensors_restore(void)
{
	while (!mqtt_is_connected()) {
		vTaskDelay(pdMS_TO_TICKS(100));
	}

	xSemaphoreTake(s_restore_lock, portMAX_DELAY);
	s_restoring = true;
	xSemaphoreGive(s_restore_lock);

	// The retained message, if there is one, is delivered right after this.
	const bool subscribed = esp_mqtt_client_subscribe(mqtt_client(), MQTT_TOPIC_SENSORS_STATE, 1) >= 0;
	if (subscribed) {
		xSemaphoreTake(s_restore_done, pdMS_TO_TICKS(MQTT_RESTORE_TIMEOUT_MS));
	} else {
		ESP_LOGW(TAG, "Could not subscribe to %s, keeping the default sensor state", MQTT_TOPIC_SENSORS_STATE);
	}

	// Close the window: a state arriving after this point is ignored, and one
	// that is being applied right now finishes first, so what is published
	// below always includes it.
	xSemaphoreTake(s_restore_lock, portMAX_DELAY);
	s_restoring = false;
	const bool restored = s_restored;
	xSemaphoreGive(s_restore_lock);

	// Stop listening, so the state published below does not come back to us.
	if (subscribed) {
		esp_mqtt_client_unsubscribe(mqtt_client(), MQTT_TOPIC_SENSORS_STATE);
	}
	if (subscribed && !restored) {
		ESP_LOGI(TAG, "No retained sensor state found, using the defaults");
	}

	publish_sensor_state();
}

esp_err_t mqtt_sensors_init(void)
{
	// Defaults first: a restored state (or a later command) overrides them.
	payload_level_init();

	s_restore_lock = xSemaphoreCreateMutex();
	s_restore_done = xSemaphoreCreateBinary();
	if (s_restore_lock == NULL || s_restore_done == NULL) {
		return ESP_ERR_NO_MEM;
	}
	return ESP_OK;
}

payload_level_t mqtt_sensors_level(telemetry_source_t source)
{
	return (payload_level_t)s_payload_level[source];
}
