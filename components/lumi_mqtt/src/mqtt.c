/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mqtt_client.h"

#include "telemetry.h"
#include "lumi_mqtt.h"
#include "mqtt_internal.h"
#include "mqtt_payload.h"
#include "mqtt_cmd_sensors.h"
#include "mqtt_cmd_tof.h"
#include "mqtt_cmd_imu.h"
#include "mqtt_cmd_system.h"

/*******************************************************************************
 * DEBUG
 *******************************************************************************/
#define PRINT_PAYLOAD 0
#define ESP_LOG_MSG_SEND 0
#define ESP_LOG_MSG_PUBLISHED 0

// A legitimate command is a flat object of at most eight short pairs (~200
// bytes); anything bigger is rejected before it reaches the JSON parser.
#define MQTT_CMD_MAX_LEN 512

#define MQTT_TASK_STACK_SIZE 6144
#define MQTT_TASK_PRIORITY (tskIDLE_PRIORITY + 2)
#define MQTT_PAYLOAD_BUF_SIZE 6144

#define HEARTBEAT_INTERVAL_MS CONFIG_MVP_MQTT_HEARTBEAT_INTERVAL_MS
#define COMPACT_REPUBLISH_S CONFIG_MVP_MQTT_COMPACT_REPUBLISH_S

#define STATUS_ONLINE "{\"online\":true}"
#define STATUS_OFFLINE "{\"online\":false}"

static const char *TAG = MQTT_TAG;

static QueueHandle_t s_network_queue;
static telemetry_connectivity_fn_t s_network_is_up;
static esp_mqtt_client_handle_t s_client;
static volatile bool s_mqtt_connected;
// Set once mqtt_task drains the telemetry queue (connected and the sensor
// state restored); see mqtt_is_ready().
static volatile bool s_mqtt_ready;
static volatile uint32_t s_mqtt_send_failures;
static volatile uint32_t s_invalid_command_count;

// COMPACT deduplication: per source, the body (everything after message_id
// and timestamp) of the last COMPACT payload that was handed to the client.
// A message with the same body is not published again (unless
// COMPACT_REPUBLISH_S says it is due). Only touched by mqtt_task; an empty string
// means "nothing to compare against", so the next message is always sent.
#define DEDUP_BODY_MAX 256
static char s_last_compact_body[TELEMETRY_SOURCE_COUNT][DEDUP_BODY_MAX];
// When that body was handed to the client, for COMPACT_REPUBLISH_S.
static TickType_t s_last_compact_tick[TELEMETRY_SOURCE_COUNT];
// Set on MQTT_EVENT_CONNECTED (client task), consumed by mqtt_task: after a
// (re)connect every source publishes its current value again.
static volatile bool s_dedup_reset;

/*******************************************************************************
 * Shared with the command handlers (mqtt_internal.h)
 *******************************************************************************/
esp_mqtt_client_handle_t mqtt_client(void)
{
	return s_client;
}

void mqtt_count_send_failure(void)
{
	s_mqtt_send_failures++;
}

void mqtt_count_invalid_command(void)
{
	s_invalid_command_count++;
}

// Parses a command payload that must be exactly one flat JSON object, or
// returns NULL. cJSON recurses per nesting level and this runs on the MQTT
// client task's small stack, so anything nested is refused before parsing
// rather than risking a stack overflow. Trailing non-whitespace after the
// object (which cJSON would silently ignore) is rejected as well.
static cJSON *parse_command_object(const char *data, int len)
{
	int objects = 0;
	for (int i = 0; i < len; i++) {
		if (data[i] == '[' || (data[i] == '{' && ++objects > 1)) {
			return NULL;
		}
	}

	const char *end = NULL;
	cJSON *root = cJSON_ParseWithLengthOpts(data, (size_t)len, &end, false);
	if (root == NULL) {
		return NULL;
	}
	for (; end < data + len; end++) {
		if (!isspace((unsigned char)*end)) {
			cJSON_Delete(root);
			return NULL;
		}
	}
	return root;
}

// See mqtt_internal.h.
cJSON *mqtt_parse_command_event(const esp_mqtt_event_handle_t event)
{
	if (event->total_data_len > MQTT_CMD_MAX_LEN) {
		ESP_LOGW(TAG, "Invalid command: payload too large (%d bytes, max %d)",
				event->total_data_len, MQTT_CMD_MAX_LEN);
		s_invalid_command_count++;
		return NULL;
	}

	// esp-mqtt passes data == NULL for an empty payload.
	const char *data = (event->data != NULL) ? event->data : "";
	cJSON *root = parse_command_object(data, event->data_len);
	if (!cJSON_IsObject(root)) {
		ESP_LOGW(TAG, "Invalid command: payload is not a flat JSON object: %.*s",
				event->data_len > 64 ? 64 : event->data_len, data);
		s_invalid_command_count++;
		cJSON_Delete(root);
		return NULL;
	}
	return root;
}

/*******************************************************************************
 * Connection and dispatch
 *******************************************************************************/
static bool event_topic_is(const esp_mqtt_event_handle_t event, const char *topic)
{
	const size_t len = strlen(topic);
	return event->topic != NULL && (size_t)event->topic_len == len && memcmp(event->topic, topic, len) == 0;
}

static void mqtt_event_handler(void *args, esp_event_base_t base, int32_t id, void *data)
{
	(void)args;
	(void)base;
	esp_mqtt_event_handle_t event = data;

	switch ((esp_mqtt_event_id_t)id) {
		case MQTT_EVENT_CONNECTED:
			s_mqtt_connected = true;
			s_dedup_reset = true;
			ESP_LOGI(TAG, "MQTT connected");
			// Overwrites the retained last will from a previous drop-off.
			if (esp_mqtt_client_enqueue(s_client, MQTT_TOPIC_STATUS, STATUS_ONLINE, 0, 1, 1, true) < 0) {
				s_mqtt_send_failures++;
			}
			esp_mqtt_client_subscribe(s_client, MQTT_TOPIC_SENSORS, 1);
			esp_mqtt_client_subscribe(s_client, MQTT_TOPIC_TOF, 1);
			esp_mqtt_client_subscribe(s_client, MQTT_TOPIC_IMU, 1);
			esp_mqtt_client_subscribe(s_client, MQTT_TOPIC_SYSTEM, 1);
			break;
		case MQTT_EVENT_PUBLISHED:
			#if ESP_LOG_MSG_PUBLISHED
			ESP_LOGI(TAG, "MQTT published msg_id=%d", event->msg_id);
			#endif 
			break;
		case MQTT_EVENT_DISCONNECTED:
			s_mqtt_connected = false;
			ESP_LOGW(TAG, "MQTT disconnected");
			break;
		case MQTT_EVENT_ERROR:
			s_mqtt_send_failures++;
			ESP_LOGE(TAG, "MQTT error");
			break;
		case MQTT_EVENT_DATA:
			ESP_LOGI(TAG, "MQTT data topic=%.*s", event->topic_len, event->topic);
			if (event_topic_is(event, MQTT_TOPIC_SENSORS_STATE)) {
				mqtt_sensors_handle_restored_state(event);
			} else if (event_topic_is(event, MQTT_TOPIC_TOF)) {
				mqtt_tof_handle_command(event);
			} else if (event_topic_is(event, MQTT_TOPIC_IMU)) {
				mqtt_imu_handle_command(event);
			} else if (event_topic_is(event, MQTT_TOPIC_SYSTEM)) {
				mqtt_system_handle_command(event);
			} else {
				mqtt_sensors_handle_command(event);
			}
			break;
		default:
			break;
	}
}

static esp_err_t mqtt_init_client(void)
{
	const esp_mqtt_client_config_t config = {
		.broker.address.uri = MQTT_URI,
		.broker.verification.crt_bundle_attach = esp_crt_bundle_attach,
		.credentials.client_id = MQTT_CLIENT_ID,
		.credentials.username = MQTT_USERNAME,
		.credentials.authentication.password = MQTT_PASSWORD,
		.session.keepalive = 30,
		// Published retained by the broker once it misses the keepalive
		// (~1.5 x keepalive) or the connection drops without a DISCONNECT.
		.session.last_will.topic = MQTT_TOPIC_STATUS,
		.session.last_will.msg = STATUS_OFFLINE,
		.session.last_will.qos = 1,
		.session.last_will.retain = 1,
		.network.reconnect_timeout_ms = 5000,
		.network.timeout_ms = 10000,
	};

	s_client = esp_mqtt_client_init(&config);
	if (s_client == NULL) {
		return ESP_FAIL;
	}

	ESP_ERROR_CHECK(esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));
	ESP_ERROR_CHECK(esp_mqtt_client_start(s_client));

	return ESP_OK;
}

/*******************************************************************************
 * Telemetry send loop
 *******************************************************************************/
// Publishes the heartbeat once *next is reached. Runs on mqtt_task, between
// telemetry messages, so a heartbeat also shows that the send loop is alive.
// message_id counts every due beat, also those skipped while offline or
// rejected by the client, so a gap means "missed beat".
static void heartbeat_tick(TickType_t *next)
{
#if HEARTBEAT_INTERVAL_MS > 0
	static uint32_t seq;
	const TickType_t interval = pdMS_TO_TICKS(HEARTBEAT_INTERVAL_MS);
	const TickType_t now = xTaskGetTickCount();
	if ((int32_t)(now - *next) < 0) {
		return;
	}
	*next += interval;
	if ((int32_t)(now - *next) >= 0) {
		// Fell behind (offline or a long send): no burst of catch-up beats.
		*next = now + interval;
	}

	const uint32_t id = seq++;
	if (!s_mqtt_connected) {
		return;
	}

	char payload[96];
	int len = snprintf(payload, sizeof(payload),
			"{\"message_id\":%" PRIu32 ",\"timestamp\":%" PRIi64 ",\"uptime_s\":%" PRIu32 "}",
			id, telemetry_now_ms(), (uint32_t)(esp_timer_get_time() / 1000000LL));
	if (len <= 0 || len >= (int)sizeof(payload)) {
		return;
	}
	// store = true: without it esp-mqtt drops QoS 0 messages from enqueue.
	if (esp_mqtt_client_enqueue(s_client, MQTT_TOPIC_HEARTBEAT, payload, len, 0, 0, true) < 0) {
		s_mqtt_send_failures++;
	}
#else
	(void)next;
#endif
}

// True if COMPACT_REPUBLISH_S is on and source's last body is older than that.
static bool compact_republish_due(telemetry_source_t source)
{
#if COMPACT_REPUBLISH_S > 0
	return (xTaskGetTickCount() - s_last_compact_tick[source]) >= pdMS_TO_TICKS(COMPACT_REPUBLISH_S * 1000U);
#else
	(void)source;
	return false;
#endif
}

static void mqtt_task(void *arg)
{
	(void)arg;

	while (!s_network_is_up()) {
		ESP_LOGI(TAG, "Waiting for network before MQTT init");
		vTaskDelay(pdMS_TO_TICKS(1000));
	}

	if (mqtt_init_client() != ESP_OK) {
		ESP_LOGE(TAG, "MQTT init failed");
		vTaskDelete(NULL);
		return;
	}

	mqtt_sensors_restore();
	s_mqtt_ready = true;

	telemetry_message_t msg;
	char topic[96];
	static char payload[MQTT_PAYLOAD_BUF_SIZE];
	TickType_t next_heartbeat = xTaskGetTickCount();

	while (true) {
		heartbeat_tick(&next_heartbeat);

		// The timeout keeps the heartbeat going while no telemetry arrives;
		// it bounds the heartbeat jitter to ~100 ms.
		if (xQueueReceive(s_network_queue, &msg, pdMS_TO_TICKS(100)) != pdTRUE) {
			continue;
		}

		if (msg.source >= TELEMETRY_SOURCE_COUNT) {
			ESP_LOGE(TAG, "Unknown telemetry source %d, dropping message_id=%" PRIu32, (int)msg.source, msg.sequence);
			continue;
		}

		if (s_dedup_reset) {
			s_dedup_reset = false;
			memset(s_last_compact_body, 0, sizeof(s_last_compact_body));
		}

		const payload_level_t level = mqtt_sensors_level(msg.source);
		if (level != PAYLOAD_LEVEL_COMPACT) {
			// Leaving COMPACT forgets the last body, so switching back to
			// COMPACT publishes the current value right away.
			s_last_compact_body[msg.source][0] = '\0';
		}

		// Source switched "off" by a command: drop it here, the sensor task
		// itself keeps running.
		if (level == PAYLOAD_LEVEL_OFF) {
			continue;
		}

		if (!s_mqtt_connected) {
			ESP_LOGW(TAG, "MQTT offline, dropping old message_id=%" PRIu32 " (latest wins)", msg.sequence);
			// Don't requeue when offline - just drop to prevent queue buildup
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}

		size_t body_offset = 0;
		int payload_len = mqtt_payload_build(&msg, level, payload, sizeof(payload), &body_offset);
		if (payload_len <= 0 || payload_len >= (int)sizeof(payload)) {
			ESP_LOGE(TAG, "Payload serialization failed message_id=%" PRIu32, msg.sequence);
			continue;
		}

		// Deduplicate COMPACT payloads on their content, ignoring message_id
		// and timestamp; with COMPACT_REPUBLISH_S an unchanged body is still
		// sent once it is that old. Health is never deduplicated: it changes
		// nearly every time anyway (uptime).
		const char *body = payload + body_offset;
		const size_t body_len = (size_t)payload_len - body_offset;
		const bool dedup = body_offset > 0 && msg.source != TELEMETRY_SOURCE_HEALTH && body_len < DEDUP_BODY_MAX;
		if (dedup && strcmp(s_last_compact_body[msg.source], body) == 0 && !compact_republish_due(msg.source)) {
			continue;
		}

		int topic_len = snprintf(topic, sizeof(topic), "%s/%s", MQTT_TOPIC_BASE, mqtt_payload_topic_suffix(msg.source));
		
		#if PRINT_PAYLOAD
		printf("MQTT:  topic=%s  payload_len=%d  payload=%.*s\n", topic, payload_len, payload_len, payload);
		#endif
		if (topic_len <= 0 || topic_len >= (int)sizeof(topic)) {
			ESP_LOGE(TAG, "Topic build failed message_id=%" PRIu32, msg.sequence);
			continue;
		}

		int message_id = esp_mqtt_client_enqueue(
			s_client,
			topic,
			payload,
			payload_len,
			1,
			0,
			true);

		if (message_id < 0) {
			s_mqtt_send_failures++;
			ESP_LOGW(TAG, "MQTT enqueue failed message_id=%" PRIu32 ", dropping (backpressure)", msg.sequence);
			// Don't requeue - drop old messages to prevent queue overflow
			vTaskDelay(pdMS_TO_TICKS(500));
		} else {
			// Only remember what actually reached the client: after a failed
			// enqueue the broker still holds the previous body.
			if (dedup) {
				memcpy(s_last_compact_body[msg.source], body, body_len + 1);
				s_last_compact_tick[msg.source] = xTaskGetTickCount();
			}
			#if ESP_LOG_MSG_SEND
			ESP_LOGI(TAG, "MQTT sent message_id=%" PRIu32 " from %s", msg.sequence, mqtt_payload_topic_suffix(msg.source));
			#endif
		}
	}
}

esp_err_t mqtt_start_task(QueueHandle_t queue, telemetry_connectivity_fn_t network_is_up)
{
	if (queue == NULL || network_is_up == NULL) {
		return ESP_ERR_INVALID_ARG;
	}

	s_network_queue = queue;
	s_network_is_up = network_is_up;

	esp_err_t err = mqtt_sensors_init();
	if (err != ESP_OK) {
		return err;
	}

	BaseType_t created = xTaskCreate(
		mqtt_task,
		"mqtt_task",
		MQTT_TASK_STACK_SIZE,
		NULL,
		MQTT_TASK_PRIORITY,
		NULL);

	return (created == pdPASS) ? ESP_OK : ESP_FAIL;
}

bool mqtt_is_connected(void)
{
	return s_mqtt_connected;
}

bool mqtt_is_ready(void)
{
	return s_mqtt_ready;
}

uint32_t mqtt_get_send_failures(void)
{
	return s_mqtt_send_failures;
}

uint32_t mqtt_get_invalid_command_count(void)
{
	return s_invalid_command_count;
}
