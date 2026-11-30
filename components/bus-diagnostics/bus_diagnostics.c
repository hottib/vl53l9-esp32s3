/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "bus_diagnostics.h"

#include <stdbool.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

static const char *BUS_DIAG_TAG = "bus_diag";
static const char *SENSOR_DIAG_TAG = "sensor_diag";
static portMUX_TYPE s_bus_diag_lock = portMUX_INITIALIZER_UNLOCKED;
static bus_diag_snapshot_t s_bus_diag_stats = {0};

typedef struct {
    uint32_t read_count;
    uint32_t error_count;
    int64_t last_update_us; // 0 if never read since boot
} sensor_diag_entry_t;

static portMUX_TYPE s_sensor_diag_lock = portMUX_INITIALIZER_UNLOCKED;
static sensor_diag_entry_t s_sensor_diag[SENSOR_DIAG_SOURCE_COUNT] = {0};

void bus_diag_i2c_error(int bus_id, esp_err_t err, const char *op)
{
    taskENTER_CRITICAL(&s_bus_diag_lock);
    if (bus_id == 0) {
        s_bus_diag_stats.i2c0_errors++;
    } else {
        s_bus_diag_stats.i2c1_errors++;
    }
    taskEXIT_CRITICAL(&s_bus_diag_lock);

    ESP_LOGW(BUS_DIAG_TAG, "I2C%d error in %s: %s", bus_id, op, esp_err_to_name(err));
}

void bus_diag_i2c_lock_timeout(int bus_id, const char *owner)
{
    taskENTER_CRITICAL(&s_bus_diag_lock);
    if (bus_id == 0) {
        s_bus_diag_stats.i2c0_lock_timeouts++;
    } else {
        s_bus_diag_stats.i2c1_lock_timeouts++;
    }
    taskEXIT_CRITICAL(&s_bus_diag_lock);

    ESP_LOGW(BUS_DIAG_TAG, "I2C%d lock timeout in %s", bus_id, owner);
}

void bus_diag_spi_error(esp_err_t err, const char *op)
{
    taskENTER_CRITICAL(&s_bus_diag_lock);
    s_bus_diag_stats.spi_errors++;
    taskEXIT_CRITICAL(&s_bus_diag_lock);

    ESP_LOGW(BUS_DIAG_TAG, "SPI error in %s: %s", op, esp_err_to_name(err));
}

bus_diag_snapshot_t bus_diag_get_snapshot(void)
{
    bus_diag_snapshot_t snapshot;
    taskENTER_CRITICAL(&s_bus_diag_lock);
    snapshot = s_bus_diag_stats;
    taskEXIT_CRITICAL(&s_bus_diag_lock);
    return snapshot;
}

static bool sensor_diag_source_valid(telemetry_source_t source)
{
    return (unsigned)source < SENSOR_DIAG_SOURCE_COUNT;
}

void sensor_diag_record_read(telemetry_source_t source)
{
    if (!sensor_diag_source_valid(source)) {
        ESP_LOGE(SENSOR_DIAG_TAG, "Invalid source %d for sensor_diag_record_read", (int)source);
        return;
    }
    taskENTER_CRITICAL(&s_sensor_diag_lock);
    s_sensor_diag[source].read_count++;
    s_sensor_diag[source].last_update_us = esp_timer_get_time();
    taskEXIT_CRITICAL(&s_sensor_diag_lock);
}

void sensor_diag_record_error(telemetry_source_t source)
{
    if (!sensor_diag_source_valid(source)) {
        ESP_LOGE(SENSOR_DIAG_TAG, "Invalid source %d for sensor_diag_record_error", (int)source);
        return;
    }
    taskENTER_CRITICAL(&s_sensor_diag_lock);
    s_sensor_diag[source].error_count++;
    taskEXIT_CRITICAL(&s_sensor_diag_lock);
}

// Fills out[] with a consistent snapshot of read/error counts and the age of
// the last successful read for every tracked sensor source.
void sensor_diag_fill_snapshot(sensor_diag_payload_t *out, size_t count)
{
    int64_t now_us = esp_timer_get_time();
    taskENTER_CRITICAL(&s_sensor_diag_lock);
    for (size_t i = 0; i < count; i++) {
        out[i].readCount = s_sensor_diag[i].read_count;
        out[i].errorCount = s_sensor_diag[i].error_count;
        if (s_sensor_diag[i].last_update_us == 0) {
            out[i].lastUpdateAgeMs = UINT32_MAX;
        } else {
            int64_t age_ms = (now_us - s_sensor_diag[i].last_update_us) / 1000;
            out[i].lastUpdateAgeMs = (age_ms < 0) ? 0 : (uint32_t)age_ms;
        }
    }
    taskEXIT_CRITICAL(&s_sensor_diag_lock);
}
