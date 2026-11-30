/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "telemetry_types.h"

/** Create the shared, non-blocking producer queue. */
QueueHandle_t telemetry_queue_create(void);

/** Return the queue used by telemetry_enqueue(). */
QueueHandle_t telemetry_queue_get(void);

/** Delete the shared queue and reset the component state. */
void telemetry_queue_deinit(void);

/** Enqueue one sensor or system message without blocking the producer. */
esp_err_t telemetry_enqueue(
    telemetry_source_t source,
    uint32_t sequence,
    const void *data,
    uint16_t length);

/** Return the current wall-clock time in milliseconds since the Unix epoch. */
int64_t telemetry_now_ms(void);

/** Callback used by telemetry_sync_time() to determine network readiness. */
typedef bool (*telemetry_connectivity_fn_t)(void);

/** Initialize SNTP and wait until the system clock is synchronized. */
esp_err_t telemetry_sync_time(telemetry_connectivity_fn_t is_connected);
