/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "telemetry.h"

typedef struct {
	uint32_t i2c0_errors;
	uint32_t i2c1_errors;
	uint32_t i2c0_lock_timeouts;
	uint32_t i2c1_lock_timeouts;
	uint32_t spi_errors;
} bus_diag_snapshot_t;

/**
 * @brief Bus diagnostic I2C error counter and logging function.
 *
 * @param arg Task argument.
 */
void bus_diag_i2c_error(int bus_id, esp_err_t err, const char *op);

/**
 * @brief Bus diagnostic I2C error counter and logging function for lock timeouts.
 *
 * @param bus_id I2C bus ID.
 * @param err Error code.
 * @param op Operation description.
 */

void bus_diag_i2c_lock_timeout(int bus_id, const char *owner);


/**
 * @brief Bus diagnostic SPI error counter and logging function.
 *
 * @param err Error code.
 * @param op Operation description.
 */
void bus_diag_spi_error(esp_err_t err, const char *op);

/**
 * @brief Get a snapshot of the current bus diagnostic counters.
 *
 * @return bus_diag_snapshot_t Snapshot of bus diagnostic counters.
 */
bus_diag_snapshot_t bus_diag_get_snapshot(void);

/**
 * @brief Record a successful sensor read for per-source health tracking.
 *
 * Call this once per successful read from a sensor module (e.g. imu_module.c)
 * so a stuck/failing sensor can be identified individually in telemetry
 * instead of only as a shared I2C/SPI bus error count.
 *
 * @param source Telemetry source of the sensor that was read (must be < TELEMETRY_SOURCE_HEALTH).
 */
void sensor_diag_record_read(telemetry_source_t source);

/**
 * @brief Record a failed sensor read for per-source health tracking.
 *
 * @param source Telemetry source of the sensor whose read failed (must be < TELEMETRY_SOURCE_HEALTH).
 */
void sensor_diag_record_error(telemetry_source_t source);

/**
 * @brief Fills out[] with a consistent snapshot of read/error counts and the
 * age of the last successful read for every tracked sensor source.
 *
 * @param out Array of at least `count` entries to fill.
 * @param count Number of sensor sources to snapshot (SENSOR_DIAG_SOURCE_COUNT).
 */
void sensor_diag_fill_snapshot(sensor_diag_payload_t *out, size_t count);
