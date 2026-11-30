/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <inttypes.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "telemetry.h"

static const char *TAG = "telemetry";
static QueueHandle_t s_telemetry_queue;

QueueHandle_t telemetry_queue_create(void)
{
    if (s_telemetry_queue == NULL) {
        s_telemetry_queue = xQueueCreate(
            TELEMETRY_QUEUE_LENGTH,
            sizeof(telemetry_message_t));
    }

    return s_telemetry_queue;
}

QueueHandle_t telemetry_queue_get(void)
{
    return s_telemetry_queue;
}

void telemetry_queue_deinit(void)
{
    if (s_telemetry_queue != NULL) {
        vQueueDelete(s_telemetry_queue);
        s_telemetry_queue = NULL;
    }
}

esp_err_t telemetry_enqueue(
    telemetry_source_t source,
    uint32_t sequence,
    const void *data,
    uint16_t length)
{
    if (s_telemetry_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (length > TELEMETRY_MAX_PAYLOAD) {
        return ESP_ERR_INVALID_ARG;
    }
    if (data == NULL && length > 0) {
        return ESP_ERR_INVALID_ARG;
    }

    telemetry_message_t message = {0};
    message.source = source;
    message.sequence = sequence;
    message.timestamp_ms = telemetry_now_ms();
    message.payload_len = length;

    if (length > 0) {
        memcpy(message.payload, data, length);
    }

    if (xQueueSend(s_telemetry_queue, &message, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Queue full -> drop source=%d seq=%" PRIu32,
                 (int)source, sequence);
        return ESP_FAIL;
    }

    return ESP_OK;
}
