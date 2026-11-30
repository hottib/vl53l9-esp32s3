/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bgt60tr13_presence.h"
#include "vl53l8cx_module.h"

#define TELEMETRY_QUEUE_LENGTH 64

typedef enum {
    TELEMETRY_SOURCE_TOF = 0,
    TELEMETRY_SOURCE_IMU = 1,
    TELEMETRY_SOURCE_LIGHT = 2,
    TELEMETRY_SOURCE_BARO = 3,
    TELEMETRY_SOURCE_RADAR = 4,
    TELEMETRY_SOURCE_HEALTH = 5,
} telemetry_source_t;

typedef enum {
    DOOR_CLOSED = 0,
    DOOR_OPEN = 1,
    DOOR_UNKNOWN = 2,
} tof_state_t;

typedef struct {
    int16_t distance_mm[VL53L8CX_RESOLUTION_4X4 * VL53L8CX_NB_TARGET_PER_ZONE];
    uint8_t target_status[VL53L8CX_RESOLUTION_4X4 * VL53L8CX_NB_TARGET_PER_ZONE];
    uint8_t std_div[VL53L8CX_RESOLUTION_4X4 * VL53L8CX_NB_TARGET_PER_ZONE];
    int filt1_count;
    int filt2_count;
    tof_state_t door_state; //compact
    tof_state_t door_state2; //compact
} tof_data_payload_t;

typedef struct {
    bool accel_kick;
    bool moving; //compact
    float avg_az;
    float z_gravity_avg;
    float current_vz; // useful?
    float altitude; // useful?
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
} imu_data_payload_t;

typedef struct {
    uint32_t sum;
    bool light_on; //compact
    uint32_t CH1_R;
    uint32_t CH2_G;
    uint32_t CH3_B;
    uint32_t CH4_GreenX;
    uint32_t CH5_Clear;
    uint32_t CH6_IR;
} light_data_payload;

typedef struct {
    // Four independent floor/trip predictors, all fed by the same BME690
    // readings (see floor_predictor.md and baro_task in barometer_module.c).

    // Predictor 1 (p): pressure only, continuously tracked, no gating
    int p_pred_floor_abs;
    int p_pred_floor_clip; //compact
    int p_pred_trip;  // compact
    int p_trend;      // -1 = down, 0 = stationary, 1 = up (see p_trend_label_t)
    int p_run_state;  // 0 = idle (resting on a plateau), 1 = moving (see p_trend_run_state_t)

    // Predictor 2 (p-a): pressure gated on IMU-detected motion start/stop
    int p_a_pred_floor_abs;
    int p_a_pred_floor_clip; // compact
    int p_a_pred_trip;  // compact
    int p_a_trend;     // -1 = down, 0 = stationary/noise kick, 1 = up (see p_trend_label_t)
    int p_a_run_state; // 0 = idle (resting on a plateau), 1 = moving (see p_a_run_state_t)
    // Predictor 3 (p-d): pressure gated on door close/open
    int p_d_pred_floor_abs;
    int p_d_pred_floor_clip; //compact
    int p_d_pred_trip; //compact
    // Predictor 4 (p-d-m): pressure gated on door close/open AND IMU-detected motion
    int p_d_m_pred_floor_abs;
    int p_d_m_pred_floor_clip; //compact
    int p_d_m_pred_trip; //compact

    // 
    float pressure; 
    float pressure_avg;

    float relative_altitude;
    float absolute_altitude;
    float temp; 
    float humidity;
} baro_data_payload_t;

typedef struct {
    float micro_energy;  
    float macro_energy;
    int32_t bin_index;
    float distance_m;
    bgt60_presence_state_t presence_estimation; //compact
} radar_data_payload_t;

// Per-sensor read/error/staleness counters, indexed by telemetry_source_t
// (TOF, IMU, LIGHT, BARO, RADAR - SYSTEM is health_task itself and is not
// tracked). A sensor module that never calls sensor_diag_record_read/error
// (see bus_diagnostics.h) simply reports all-zero here.
typedef struct {
    uint32_t readCount;
    uint32_t errorCount;
    uint32_t lastUpdateAgeMs; // ms since last successful read, as of this snapshot; UINT32_MAX if never read
} sensor_diag_payload_t;

#define SENSOR_DIAG_SOURCE_COUNT TELEMETRY_SOURCE_HEALTH
#define TELEMETRY_SOURCE_COUNT (TELEMETRY_SOURCE_HEALTH + 1)

// Number of CPU cores this target reports usage for (ESP32-S3, dual core).
#define HEALTH_CPU_CORE_COUNT 2

typedef struct {
    uint32_t bootId; 
    uint32_t firmwareVersion;
    uint32_t uptimeSeconds;
    uint32_t bootCount; //compact
    uint8_t resetReason; //compact
    uint32_t freeHeapBytes; //compact
    uint32_t minFreeHeapBytes; //compact
    uint32_t largestFreeBlockBytes;//compact
    int8_t wifiRssi; //compact
    uint32_t wifiReconnectCount; 
    uint32_t mqttSendFailures; //compact
    uint32_t invalidCommandCount; //compact
    uint32_t i2c0_errors;
    uint32_t i2c1_errors;
    uint32_t i2c0_lock_timeouts;
    uint32_t i2c1_lock_timeouts;
    uint32_t spi_errors;
    sensor_diag_payload_t sensorDiag[SENSOR_DIAG_SOURCE_COUNT];
    uint8_t cpuUsagePercentCore[HEALTH_CPU_CORE_COUNT]; // busy%, index = FreeRTOS core ID
    uint16_t cpuTemperatureC; //compact
    uint16_t loopTimeAvg;
    uint16_t loopTimeMax;
} health_data_payload_t;

typedef struct {
    tof_data_payload_t tof_data;
    imu_data_payload_t imu_data;
    baro_data_payload_t baro_data;
    radar_data_payload_t radar_data;
    light_data_payload light_data;
    health_data_payload_t health_info;
} telemetry_payload_t;

#define TELEMETRY_MAX_PAYLOAD sizeof(telemetry_payload_t)

typedef struct {
    telemetry_source_t source;
    uint32_t sequence;
    int64_t timestamp_ms;
    uint16_t payload_len;
    uint8_t payload[TELEMETRY_MAX_PAYLOAD];
} telemetry_message_t;

