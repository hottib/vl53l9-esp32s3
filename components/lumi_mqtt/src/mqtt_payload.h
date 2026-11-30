/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include <stddef.h>

#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

// Per-source publishing level, set by the "off"/"compact"/"full" commands on
// the sensors topic. It only affects what is sent over MQTT: the sensor tasks
// keep running and collecting full-fidelity data at every level, because
// other tasks (state machine, floor predictors) depend on it. FULL and
// COMPACT change the JSON built in mqtt_payload_build(); OFF drops the
// source's messages in mqtt_task() before anything is built or sent.
typedef enum {
	PAYLOAD_LEVEL_FULL = 0,
	PAYLOAD_LEVEL_COMPACT,
	PAYLOAD_LEVEL_OFF,
} payload_level_t;

// Writes msg as JSON into payload at the given level (FULL or COMPACT).
// Returns the length like snprintf(): <= 0 or >= payload_size means it failed.
// For a COMPACT payload *body_offset is set to where the fields after the
// message_id/timestamp header start, so mqtt_task can compare the content of
// two payloads (deduplication); it is 0 for FULL and fallback payloads.
int mqtt_payload_build(const telemetry_message_t *msg, payload_level_t level, char *payload, size_t payload_size,
		size_t *body_offset);

// Last part of the telemetry topic for a source, e.g. "tof" or "system".
const char *mqtt_payload_topic_suffix(telemetry_source_t source);

#ifdef __cplusplus
}
#endif
