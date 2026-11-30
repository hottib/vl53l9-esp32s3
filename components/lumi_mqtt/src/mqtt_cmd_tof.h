/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "mqtt_client.h"

#ifdef __cplusplus
extern "C" {
#endif

// Handles a message on MQTT_TOPIC_TOF and answers it on MQTT_TOPIC_TOF_STATE.
void mqtt_tof_handle_command(const esp_mqtt_event_handle_t event);

#ifdef __cplusplus
}
#endif
