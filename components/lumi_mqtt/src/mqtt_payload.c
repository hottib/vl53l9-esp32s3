/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <inttypes.h>
#include <stdio.h>

#include "telemetry.h"
#include "tof_module.h"
#include "mqtt_payload.h"


/*******************************************************************************
* Telemetry Payload Schema Versions
*
* Deliberately NOT configurable via Kconfig: these numbers are coupled to the
* JSON format produced in mqtt_payload_build() below. Changing them through
* menuconfig without a matching code change would report a wrong
* schemaVersion while the actual payload format stays the same - so they are
* maintained as compile-time constants directly in code instead.
********************************************************************************/
#define SCHEMA_VERSION_RADAR 1
#define SCHEMA_VERSION_IMU 1
#define SCHEMA_VERSION_LIGHT 1
#define SCHEMA_VERSION_TOF 1
#define SCHEMA_VERSION_BARO 2
#define SCHEMA_VERSION_SYSTEM 1

#define TOF_SAMPLE_COUNT (VL53L8CX_RESOLUTION_4X4 * VL53L8CX_NB_TARGET_PER_ZONE)

static bool append_json_i16_array(char *payload, size_t payload_size, size_t *used, const int16_t *data, size_t count)
{
	int written = snprintf(payload + *used, payload_size - *used, "[");
	if (written <= 0 || (size_t)written >= (payload_size - *used)) {
		return false;
	}
	*used += (size_t)written;

	for (size_t i = 0; i < count; i++) {
		written = snprintf(payload + *used, payload_size - *used, (i == 0) ? "%d" : ",%d", (int)data[i]);
		if (written <= 0 || (size_t)written >= (payload_size - *used)) {
			return false;
		}
		*used += (size_t)written;
	}

	written = snprintf(payload + *used, payload_size - *used, "]");
	if (written <= 0 || (size_t)written >= (payload_size - *used)) {
		return false;
	}
	*used += (size_t)written;

	return true;
}

static bool append_json_u8_array(char *payload, size_t payload_size, size_t *used, const uint8_t *data, size_t count)
{
	int written = snprintf(payload + *used, payload_size - *used, "[");
	if (written <= 0 || (size_t)written >= (payload_size - *used)) {
		return false;
	}
	*used += (size_t)written;

	for (size_t i = 0; i < count; i++) {
		written = snprintf(payload + *used, payload_size - *used, (i == 0) ? "%u" : ",%u", (unsigned)data[i]);
		if (written <= 0 || (size_t)written >= (payload_size - *used)) {
			return false;
		}
		*used += (size_t)written;
	}

	written = snprintf(payload + *used, payload_size - *used, "]");
	if (written <= 0 || (size_t)written >= (payload_size - *used)) {
		return false;
	}
	*used += (size_t)written;

	return true;
}

const char *mqtt_payload_topic_suffix(telemetry_source_t source)
{
	switch (source) {
		case TELEMETRY_SOURCE_TOF:
			return "tof";
		case TELEMETRY_SOURCE_IMU:
			return "imu";
		case TELEMETRY_SOURCE_LIGHT:
			return "light";
		case TELEMETRY_SOURCE_BARO:
			return "baro";
		case TELEMETRY_SOURCE_RADAR:
			return "radar";
		case TELEMETRY_SOURCE_HEALTH:
			return "system";
		default:
			return "unknown";
	}
}

// Writes the COMPACT fields of msg, i.e. everything after the message_id /
// timestamp header up to the closing brace. Kept apart from the header so
// mqtt_task can deduplicate on it. Returns like snprintf(), or -1 if the
// source or payload_len is unknown.
static int build_compact_body(const telemetry_message_t *msg, char *body, size_t body_size)
{
	switch (msg->source) {
		case TELEMETRY_SOURCE_RADAR:
			if (msg->payload_len == sizeof(radar_data_payload_t)) {
				const radar_data_payload_t *p = (const radar_data_payload_t *)msg->payload;
				return snprintf(body, body_size,
							"\"presence\":%d,\"schemaVersion\":%u}",
							(int)p->presence_estimation,
							(unsigned)SCHEMA_VERSION_RADAR);
			}
			break;
		case TELEMETRY_SOURCE_IMU:
			if (msg->payload_len == sizeof(imu_data_payload_t)) {
				const imu_data_payload_t *p = (const imu_data_payload_t *)msg->payload;
				return snprintf(body, body_size,
							"\"moving\":%s,\"schemaVersion\":%u}",
							p->moving ? "true" : "false",
							(unsigned)SCHEMA_VERSION_IMU);
			}
			break;
		case TELEMETRY_SOURCE_LIGHT:
			if (msg->payload_len == sizeof(light_data_payload)) {
				const light_data_payload *p = (const light_data_payload *)msg->payload;
				return snprintf(body, body_size,
							"\"on\":%s,\"schemaVersion\":%u}",
							p->light_on ? "true" : "false",
							(unsigned)SCHEMA_VERSION_LIGHT);
			}
			break;
		case TELEMETRY_SOURCE_TOF:
			if (msg->payload_len == sizeof(tof_data_payload_t)) {
				const tof_data_payload_t *p = (const tof_data_payload_t *)msg->payload;
				return snprintf(body, body_size,
							"\"door_state\":%d,\"schemaVersion\":%u}",
							(int)p->door_state,
							(unsigned)SCHEMA_VERSION_TOF);
			}
			break;
		case TELEMETRY_SOURCE_BARO:
			if (msg->payload_len == sizeof(baro_data_payload_t)) {
				const baro_data_payload_t *p = (const baro_data_payload_t *)msg->payload;
				return snprintf(body, body_size,
							"\"p_pred_floor_clip\":%d,\"p_pred_trip\":%d"
							",\"p_a_pred_floor_clip\":%d,\"p_a_pred_trip\":%d"
							",\"p_d_pred_floor_clip\":%d,\"p_d_pred_trip\":%d"
							",\"p_d_m_pred_floor_clip\":%d,\"p_d_m_pred_trip\":%d"
							",\"schemaVersion\":%u}",
							p->p_pred_floor_clip, p->p_pred_trip,
							p->p_a_pred_floor_clip, p->p_a_pred_trip,
							p->p_d_pred_floor_clip, p->p_d_pred_trip,
							p->p_d_m_pred_floor_clip, p->p_d_m_pred_trip,
							(unsigned)SCHEMA_VERSION_BARO);
			}
			break;
		case TELEMETRY_SOURCE_HEALTH:
			if (msg->payload_len == sizeof(health_data_payload_t)) {
				const health_data_payload_t *p = (const health_data_payload_t *)msg->payload;
				return snprintf(body, body_size,
							"\"boot_count\":%" PRIu32 ",\"reset_reason\":%u"
							",\"free_heap\":%" PRIu32 ",\"min_free_heap\":%" PRIu32 ",\"largest_free_block\":%" PRIu32
							",\"wifi_rssi\":%d,\"wifi_send_failures\":%" PRIu32 ",\"invalid_command_count\":%" PRIu32
							",\"cpu_temperature_c\":%u,\"schemaVersion\":%u}",
							p->bootCount, (unsigned)p->resetReason,
							p->freeHeapBytes, p->minFreeHeapBytes, p->largestFreeBlockBytes,
							(int)p->wifiRssi, p->mqttSendFailures, p->invalidCommandCount,
							(unsigned)p->cpuTemperatureC,
							(unsigned)SCHEMA_VERSION_SYSTEM);
			}
			break;
		default:
			break;
	}

	return -1;
}

int mqtt_payload_build(const telemetry_message_t *msg, payload_level_t level, char *payload, size_t payload_size,
		size_t *body_offset)
{
	*body_offset = 0;

	if (level == PAYLOAD_LEVEL_COMPACT) {
		int header = snprintf(payload, payload_size,
					"{\"message_id\":%" PRIu32 ",\"timestamp\":%" PRIi64 ",",
					msg->sequence, msg->timestamp_ms);
		if (header <= 0 || (size_t)header >= payload_size) {
			return -1;
		}

		int body = build_compact_body(msg, payload + header, payload_size - (size_t)header);
		if (body > 0) {
			if ((size_t)body >= payload_size - (size_t)header) {
				return -1;
			}
			*body_offset = (size_t)header;
			return header + body;
		}
		// Unknown source or payload_len: fall through to the generic payload
		// at the end, same as FULL does.
	}

	switch (msg->source) {
		case TELEMETRY_SOURCE_RADAR:
			if (msg->payload_len == sizeof(radar_data_payload_t)) {
				const radar_data_payload_t *p = (const radar_data_payload_t *)msg->payload;

				return snprintf(payload, payload_size,
							"{\"message_id\":%" PRIu32
							",\"timestamp\":%" PRIi64 ",\"bin_index\":%" PRIi32
							",\"distance_m\":%.3f,\"macro_energy\":%.3f,\"micro_energy\":%.3f,\"presence\":%d,\"schemaVersion\":%u}",
							msg->sequence, msg->timestamp_ms,
							p->bin_index, (double)p->distance_m, (double)p->macro_energy,
							(double)p->micro_energy, (int)p->presence_estimation,
							(unsigned)SCHEMA_VERSION_RADAR);
			}
			break;
		case TELEMETRY_SOURCE_IMU:
			if (msg->payload_len == sizeof(imu_data_payload_t)) {
				const imu_data_payload_t *p = (const imu_data_payload_t *)msg->payload;
				return snprintf(payload, payload_size,
							"{\"message_id\":%" PRIu32
							",\"timestamp\":%" PRIi64
							",\"moving\":%s,\"avg_az\":%.3f,\"z_gravity_avg\":%.3f"
							",\"current_vz\":%.3f,\"altitude\":%.3f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f,\"schemaVersion\":%u}",
							msg->sequence, msg->timestamp_ms,
								p->moving ? "true" : "false",
								(double)p->avg_az, (double)p->z_gravity_avg,
								(double)p->current_vz, (double)p->altitude,
								(double)p->ax, (double)p->ay, (double)p->az,
								(double)p->gx, (double)p->gy, (double)p->gz,
								(unsigned)SCHEMA_VERSION_IMU);
			}
			break;
		case TELEMETRY_SOURCE_LIGHT:
			if (msg->payload_len == sizeof(light_data_payload)) {
				const light_data_payload *p = (const light_data_payload *)msg->payload;
				return snprintf(payload, payload_size,
							"{\"message_id\":%" PRIu32
							",\"timestamp\":%" PRIi64
							",\"on\":%s,\"sum\":%" PRIu32
							",\"ch1\":%" PRIu32 ",\"ch2\":%" PRIu32 ",\"ch3\":%" PRIu32
							",\"ch4\":%" PRIu32 ",\"ch5\":%" PRIu32 ",\"ch6\":%" PRIu32 ",\"schemaVersion\":%u}",
							msg->sequence, msg->timestamp_ms,
								p->light_on ? "true" : "false", p->sum,
								p->CH1_R, p->CH2_G, p->CH3_B, p->CH4_GreenX, p->CH5_Clear, p->CH6_IR,
								(unsigned)SCHEMA_VERSION_LIGHT);
			}
			break;
		case TELEMETRY_SOURCE_TOF:
			if (msg->payload_len == sizeof(tof_data_payload_t)) {
				const tof_data_payload_t *p = (const tof_data_payload_t *)msg->payload;

				size_t used = 0;
				int written = snprintf(payload, payload_size,
						"{\"message_id\":%" PRIu32
						",\"timestamp\":%" PRIi64
						", \"filter1_count\":%d, \"filter2_count\":%d"
						", \"door_state2\":%d"
							",\"door_state\":%d,\"distance_mm\":",
							msg->sequence, msg->timestamp_ms, (int)p->filt1_count, (int)p->filt2_count, (int)p->door_state2, (int)p->door_state);
				if (written <= 0 || (size_t)written >= payload_size) {
					return -1;
				}
				used = (size_t)written;

				if (!append_json_i16_array(payload, payload_size, &used, p->distance_mm, TOF_SAMPLE_COUNT)) {
					return -1;
				}

				written = snprintf(payload + used, payload_size - used, ",\"target_status\":");
				if (written <= 0 || (size_t)written >= (payload_size - used)) {
					return -1;
				}
				used += (size_t)written;

				if (!append_json_u8_array(payload, payload_size, &used, p->target_status, TOF_SAMPLE_COUNT)) {
					return -1;
				}

				written = snprintf(payload + used, payload_size - used, ",\"std_div\":");
				if (written <= 0 || (size_t)written >= (payload_size - used)) {
					return -1;
				}
				used += (size_t)written;

				if (!append_json_u8_array(payload, payload_size, &used, p->std_div, TOF_SAMPLE_COUNT)) {
					return -1;
				}

				written = snprintf(payload + used, payload_size - used,
							",\"schemaVersion\":%u}",
							(unsigned)SCHEMA_VERSION_TOF);
				if (written <= 0 || (size_t)written >= (payload_size - used)) {
					return -1;
				}
				used += (size_t)written;

				return (int)used;

			}
			break;
		case TELEMETRY_SOURCE_BARO:
			if (msg->payload_len == sizeof(baro_data_payload_t)) {
				const baro_data_payload_t *p = (const baro_data_payload_t *)msg->payload;

				return snprintf(payload, payload_size,
							"{\"message_id\":%" PRIu32
							",\"timestamp\":%" PRIi64
							",\"p_pred_floor_abs\":%d,\"p_pred_floor_clip\":%d,\"p_pred_trip\":%d,\"p_trend\":%d,\"p_run_state\":%d"
							",\"p_a_pred_floor_abs\":%d,\"p_a_pred_floor_clip\":%d,\"p_a_pred_trip\":%d,\"p_a_trend\":%d,\"p_a_run_state\":%d"
							",\"p_d_pred_floor_abs\":%d,\"p_d_pred_floor_clip\":%d,\"p_d_pred_trip\":%d"
							",\"p_d_m_pred_floor_abs\":%d,\"p_d_m_pred_floor_clip\":%d,\"p_d_m_pred_trip\":%d"
							",\"relative_altitude\":%.2f,\"absolute_altitude\":%.2f,\"pressure\":%.2f,\"pressure_avg\":%.2f,\"temp\":%.2f,\"humidity\":%.2f,\"schemaVersion\":%u}",
							msg->sequence, msg->timestamp_ms,
								p->p_pred_floor_abs, p->p_pred_floor_clip, p->p_pred_trip, p->p_trend, p->p_run_state,
								p->p_a_pred_floor_abs, p->p_a_pred_floor_clip, p->p_a_pred_trip, p->p_a_trend, p->p_a_run_state,
								p->p_d_pred_floor_abs, p->p_d_pred_floor_clip, p->p_d_pred_trip,
								p->p_d_m_pred_floor_abs, p->p_d_m_pred_floor_clip, p->p_d_m_pred_trip,
								(double)p->relative_altitude, (double)p->absolute_altitude,
								(double)p->pressure, (double)p->pressure_avg, (double)p->temp, (double)p->humidity,
								(unsigned)SCHEMA_VERSION_BARO);
			}
			break;
		case TELEMETRY_SOURCE_HEALTH:
			if (msg->payload_len == sizeof(health_data_payload_t)) {
				const health_data_payload_t *p = (const health_data_payload_t *)msg->payload;

				size_t used = 0;
				int written = snprintf(payload, payload_size,
						"{\"message_id\":%" PRIu32
						",\"timestamp\":%" PRIi64
						",\"boot_id\":%" PRIu32 ",\"firmware_version\":%" PRIu32
						",\"uptime_s\":%" PRIu32 ",\"boot_count\":%" PRIu32 ",\"reset_reason\":%u"
						",\"free_heap\":%" PRIu32 ",\"min_free_heap\":%" PRIu32 ",\"largest_free_block\":%" PRIu32
						",\"wifi_rssi\":%d,\"wifi_reconnect_count\":%" PRIu32 ",\"wifi_send_failures\":%" PRIu32
						",\"invalid_command_count\":%" PRIu32
						",\"i2c0_errors\":%" PRIu32 ",\"i2c1_errors\":%" PRIu32
						",\"i2c0_lock_timeouts\":%" PRIu32 ",\"i2c1_lock_timeouts\":%" PRIu32 ",\"spi_errors\":%" PRIu32
						",\"sensor_diag\":[",
						msg->sequence, msg->timestamp_ms,
							p->bootId, p->firmwareVersion,
							p->uptimeSeconds, p->bootCount, (unsigned)p->resetReason,
							p->freeHeapBytes, p->minFreeHeapBytes, p->largestFreeBlockBytes,
							(int)p->wifiRssi, p->wifiReconnectCount, p->mqttSendFailures,
							p->invalidCommandCount,
							p->i2c0_errors, p->i2c1_errors,
							p->i2c0_lock_timeouts, p->i2c1_lock_timeouts, p->spi_errors);
				if (written <= 0 || (size_t)written >= payload_size) {
					return -1;
				}
				used = (size_t)written;

				// One entry per telemetry_source_t below TELEMETRY_SOURCE_HEALTH
				// (tof, imu, light, baro, radar) - see sensor_diag_payload_t.
				for (size_t i = 0; i < SENSOR_DIAG_SOURCE_COUNT; i++) {
					written = snprintf(payload + used, payload_size - used,
							"%s{\"source\":%u,\"reads\":%" PRIu32 ",\"errors\":%" PRIu32 ",\"age_ms\":%" PRIu32 "}",
							(i == 0) ? "" : ",",
							(unsigned)i, p->sensorDiag[i].readCount, p->sensorDiag[i].errorCount, p->sensorDiag[i].lastUpdateAgeMs);
					if (written <= 0 || (size_t)written >= (payload_size - used)) {
						return -1;
					}
					used += (size_t)written;
				}

				written = snprintf(payload + used, payload_size - used,
						"],\"cpu_usage_percent_core0\":%u,\"cpu_usage_percent_core1\":%u,\"cpu_temperature_c\":%u,\"loop_time_avg\":%u,\"loop_time_max\":%u,\"schemaVersion\":%u}",
						(unsigned)p->cpuUsagePercentCore[0], (unsigned)p->cpuUsagePercentCore[1], (unsigned)p->cpuTemperatureC,
						(unsigned)p->loopTimeAvg, (unsigned)p->loopTimeMax,
						(unsigned)SCHEMA_VERSION_SYSTEM);
				if (written <= 0 || (size_t)written >= (payload_size - used)) {
					return -1;
				}
				used += (size_t)written;

				return (int)used;
			}
			break;
		default:
			break;
	}

	return snprintf(payload, payload_size,
				"{\"message_id\":%" PRIu32
				",\"timestamp\":%" PRIi64 ",\"payload_len\":%u,\"schemaVersion\":0}",
				msg->sequence, msg->timestamp_ms, (unsigned)msg->payload_len);
}
