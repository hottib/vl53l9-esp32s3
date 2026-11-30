/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <inttypes.h>
#include <stdlib.h>
#include <time.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_sntp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "telemetry.h"

static const char *TAG = "telemetry_time";

int64_t telemetry_now_ms(void)
{
    struct timeval time_value;
    gettimeofday(&time_value, NULL);
    return ((int64_t)time_value.tv_sec * 1000) +
           ((int64_t)time_value.tv_usec / 1000);
}

esp_err_t telemetry_sync_time(telemetry_connectivity_fn_t is_connected)
{
    if (is_connected == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    while (!is_connected()) {
        ESP_LOGI(TAG, "Waiting for network before SNTP sync");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    setenv("TZ", "UTC0", 1);
    tzset();

    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_init();

    while (esp_sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    ESP_LOGI(TAG, "Time synchronized, Unix timestamp: %" PRId64 " ms",
             telemetry_now_ms());
    return ESP_OK;
}
