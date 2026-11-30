/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "sensor_events.h"

ESP_EVENT_DEFINE_BASE(SENSOR_EVENTS);

esp_event_loop_handle_t g_sensor_event_loop = NULL;

esp_err_t sensor_events_init(void)
{
    const esp_event_loop_args_t loop_args = {
        .queue_size = 8,
        .task_name = "sensor_evt_loop",
        .task_priority = tskIDLE_PRIORITY + 3,
        .task_stack_size = 3072,
        .task_core_id = tskNO_AFFINITY,
    };

    return esp_event_loop_create(&loop_args, &g_sensor_event_loop);
}
