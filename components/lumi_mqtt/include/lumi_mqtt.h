/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "esp_err.h"
#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

// Starts mqtt_task, which waits until network_is_up() returns true, connects
// to the broker and then sends every message from queue.
esp_err_t mqtt_start_task(QueueHandle_t queue, telemetry_connectivity_fn_t network_is_up);
bool mqtt_is_connected(void);

// True once the first broker connection is up and the boot-time sensor state
// restore is done, i.e. from when the telemetry queue is drained. Stays true
// across later reconnects.
bool mqtt_is_ready(void);
uint32_t mqtt_get_send_failures(void);
uint32_t mqtt_get_invalid_command_count(void);

#ifdef __cplusplus
}
#endif


