/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "lumi_health.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "soc/soc_caps.h"


#include "lumi_wifi.h"
#include "lumi_mqtt.h"
#include "bus_diagnostics.h"

/*DEBUGGING*/
#define PRINT_HEALTH 0
/* Task-Liste + Runtime-Stats (vTaskList/vTaskGetRunTimeStats) werden ueber
   die Kconfig-Option MVP_HEALTH_PRINT_RUNTIME_STATS gesteuert
   ("MVP Sensor Device Configuration" -> "Debugging" in idf.py menuconfig).
   Nur fuer Debugging/Profiling gedacht, kostet dauerhaft ca. 7 KB RAM. */

#if SOC_TEMP_SENSOR_SUPPORTED
#include "driver/temperature_sensor.h"
#endif

static const char *TAG = "health_task";

#if CONFIG_MVP_HEALTH_PRINT_RUNTIME_STATS
#define HEALTH_TASKLIST_BUF_LEN 3072
#define HEALTH_RTSTATS_BUF_LEN 4096
static char s_task_list_buf[HEALTH_TASKLIST_BUF_LEN];
static char s_runtime_stats_buf[HEALTH_RTSTATS_BUF_LEN];
#endif

#define HEALTH_TASK_INTERVAL_MS (CONFIG_MVP_HEALTH_INTERVAL_S * 1000)

static uint32_t parse_version_code(const char *version)
{
    unsigned int major = 0;
    unsigned int minor = 0;
    unsigned int patch = 0;

    if (version == NULL) {
        return 0;
    }

    int parsed = sscanf(version, "%u.%u.%u", &major, &minor, &patch);
    if (parsed < 1) {
        return 0;
    }
    if (parsed < 2) {
        minor = 0;
    }
    if (parsed < 3) {
        patch = 0;
    }

    return ((major & 0x3FFU) << 22) | ((minor & 0x3FFU) << 12) | (patch & 0xFFFU);
}

static uint32_t load_and_increment_boot_count(void)
{
    nvs_handle_t nvs;
    uint32_t boot_count = 0;

    esp_err_t err = nvs_open("sys", NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        return 0;
    }

    err = nvs_get_u32(nvs, "boot_count", &boot_count);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        return 0;
    }

    boot_count++;
    if (nvs_set_u32(nvs, "boot_count", boot_count) == ESP_OK) {
        (void)nvs_commit(nvs);
    }
    nvs_close(nvs);
    return boot_count;
}

/* total_runtime from uxTaskGetSystemState() is a single wall-clock counter
   shared by all cores, while each IDLE task's ulRunTimeCounter accumulates
   independently per core. So per-core busy% has to be derived from that
   core's own IDLE task against the shared total_delta, one core at a time -
   summing the IDLE tasks first (as a single-core formula would) compares
   an up-to-Nx idle figure against a 1x total and produces nonsense. */
static void sample_cpu_usage_percent(uint8_t out_percent[HEALTH_CPU_CORE_COUNT])
{
    for (int c = 0; c < HEALTH_CPU_CORE_COUNT; c++) {
        out_percent[c] = 0;
    }

#if (configUSE_TRACE_FACILITY == 1) && (configGENERATE_RUN_TIME_STATS == 1)
    static configRUN_TIME_COUNTER_TYPE prev_total_runtime = 0;
    static configRUN_TIME_COUNTER_TYPE prev_idle_runtime[HEALTH_CPU_CORE_COUNT] = {0};

    UBaseType_t task_count = uxTaskGetNumberOfTasks();
    if (task_count == 0) {
        return;
    }

    TaskStatus_t *task_status = pvPortMalloc(task_count * sizeof(TaskStatus_t));
    if (task_status == NULL) {
        return;
    }

    configRUN_TIME_COUNTER_TYPE total_runtime = 0;
    UBaseType_t actual_count = uxTaskGetSystemState(task_status, task_count, &total_runtime);
    if (actual_count == 0 || total_runtime == 0) {
        vPortFree(task_status);
        return;
    }

    configRUN_TIME_COUNTER_TYPE idle_runtime[HEALTH_CPU_CORE_COUNT] = {0};
    for (UBaseType_t i = 0; i < actual_count; i++) {
        for (int c = 0; c < HEALTH_CPU_CORE_COUNT; c++) {
            char idle_name[8];
            snprintf(idle_name, sizeof(idle_name), "IDLE%d", c);
            if (strncmp(task_status[i].pcTaskName, idle_name, strlen(idle_name)) == 0) {
                idle_runtime[c] += task_status[i].ulRunTimeCounter;
                break;
            }
        }
    }
    vPortFree(task_status);

    if (prev_total_runtime == 0 || total_runtime <= prev_total_runtime) {
        prev_total_runtime = total_runtime;
        for (int c = 0; c < HEALTH_CPU_CORE_COUNT; c++) {
            prev_idle_runtime[c] = idle_runtime[c];
        }
        return;
    }

    configRUN_TIME_COUNTER_TYPE total_delta = total_runtime - prev_total_runtime;
    prev_total_runtime = total_runtime;

    if (total_delta == 0) {
        return;
    }

    for (int c = 0; c < HEALTH_CPU_CORE_COUNT; c++) {
        configRUN_TIME_COUNTER_TYPE idle_delta =
            (idle_runtime[c] >= prev_idle_runtime[c]) ? (idle_runtime[c] - prev_idle_runtime[c]) : 0;
        prev_idle_runtime[c] = idle_runtime[c];

        if (idle_delta > total_delta) {
            idle_delta = total_delta;
        }

        uint32_t busy_percent = 100U - (uint32_t)((idle_delta * 100U) / total_delta);
        if (busy_percent > 100U) {
            busy_percent = 100U;
        }
        out_percent[c] = (uint8_t)busy_percent;
    }
#endif
}

static uint16_t sample_cpu_temperature_c(void)
{
#if SOC_TEMP_SENSOR_SUPPORTED
    static bool temp_sensor_ready = false;
    static temperature_sensor_handle_t temp_sensor = NULL;

    if (!temp_sensor_ready) {
        temperature_sensor_config_t temp_sensor_config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
        esp_err_t err = temperature_sensor_install(&temp_sensor_config, &temp_sensor);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "CPU temperature sensor install failed: %s", esp_err_to_name(err));
            return 0;
        }
        err = temperature_sensor_enable(temp_sensor);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "CPU temperature sensor enable failed: %s", esp_err_to_name(err));
            (void)temperature_sensor_uninstall(temp_sensor);
            temp_sensor = NULL;
            return 0;
        }
        temp_sensor_ready = true;
    }

    float temp_c = 0.0f;
    esp_err_t err = temperature_sensor_get_celsius(temp_sensor, &temp_c);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "CPU temperature read failed: %s", esp_err_to_name(err));
        return 0;
    }

    if (temp_c < 0.0f) {
        return 0;
    }
    if (temp_c > 65535.0f) {
        return 65535U;
    }
    return (uint16_t)(temp_c + 0.5f);
#else
    return 0;
#endif
}

void health_task(void *arg)
{
    (void)arg;

    const uint32_t boot_id = esp_random();
    const esp_app_desc_t *app_desc = esp_app_get_description();
    const uint32_t firmware_version = parse_version_code(    app_desc->version);
    const uint32_t boot_count = load_and_increment_boot_count();
    int64_t last_loop_us = esp_timer_get_time();
    uint32_t loop_avg_ms = 0;
    uint16_t loop_max_ms = 0;
    uint32_t seq = 0;

    while (1) {
        health_data_payload_t health_info = {0};

        health_info.bootId = boot_id;
        health_info.firmwareVersion = firmware_version;
        health_info.uptimeSeconds = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        health_info.bootCount = boot_count;
        health_info.resetReason = (uint8_t)esp_reset_reason();

        health_info.freeHeapBytes = xPortGetFreeHeapSize();
        health_info.minFreeHeapBytes = xPortGetMinimumEverFreeHeapSize();
        health_info.largestFreeBlockBytes = heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT);

        health_info.wifiRssi = lumi_wifi_get_rssi();
        health_info.wifiReconnectCount = lumi_wifi_get_reconnect_count();
        health_info.mqttSendFailures = mqtt_get_send_failures();
        health_info.invalidCommandCount = mqtt_get_invalid_command_count();

        bus_diag_snapshot_t bus_snapshot = bus_diag_get_snapshot();
        health_info.i2c0_errors = bus_snapshot.i2c0_errors;
        health_info.i2c1_errors = bus_snapshot.i2c1_errors;
        health_info.i2c0_lock_timeouts = bus_snapshot.i2c0_lock_timeouts;
        health_info.i2c1_lock_timeouts = bus_snapshot.i2c1_lock_timeouts;
        health_info.spi_errors = bus_snapshot.spi_errors;

        sensor_diag_fill_snapshot(health_info.sensorDiag, SENSOR_DIAG_SOURCE_COUNT);

        int64_t now_us = esp_timer_get_time();
        uint32_t loop_ms = (uint32_t)((now_us - last_loop_us) / 1000);
        last_loop_us = now_us;
        if (loop_avg_ms == 0) {
            loop_avg_ms = loop_ms;
        } else {
            loop_avg_ms = ((loop_avg_ms * 7U) + loop_ms) / 8U;
        }
        if (loop_ms > loop_max_ms) {
            loop_max_ms = (loop_ms > 0xFFFFU) ? 0xFFFFU : (uint16_t)loop_ms;
        }

        sample_cpu_usage_percent(health_info.cpuUsagePercentCore);
        health_info.cpuTemperatureC = sample_cpu_temperature_c();
        health_info.loopTimeAvg = (loop_avg_ms > 0xFFFFU) ? 0xFFFFU : (uint16_t)loop_avg_ms;
        health_info.loopTimeMax = loop_max_ms;
    #if PRINT_HEALTH
        printf("HEALTH:\n"
               " bootId=%" PRIu32 ",\n"
               " firmwareVersion=%" PRIu32 ",\n"
               " uptimeSeconds=%" PRIu32 ",\n"
               " bootCount=%" PRIu32 ",\n"
               " resetReason=%u,\n"
               " freeHeapBytes=%" PRIu32 ",\n"
               " minFreeHeapBytes=%" PRIu32 ",\n"
               " largestFreeBlockBytes=%" PRIu32 ",\n"
               " wifiRssi=%d,\n"
               " wifiReconnectCount=%" PRIu32 ",\n"
               " mqttSendFailures=%" PRIu32 ",\n"
               " i2c0_errors=%" PRIu32 ",\n"
               " i2c1_errors=%" PRIu32 ",\n"
               " i2c0_lock_timeouts=%" PRIu32 ",\n"
               " i2c1_lock_timeouts=%" PRIu32 ",\n"
               " spi_errors=%" PRIu32 ",\n"
               " cpuUsagePercentCore0=%u, cpuUsagePercentCore1=%u,\n"
               " cpuTemperatureC=%u, loopTimeAvg=%u, loopTimeMax=%u\n",
            health_info.bootId, health_info.firmwareVersion, health_info.uptimeSeconds, health_info.bootCount, (unsigned)health_info.resetReason,
            health_info.freeHeapBytes, health_info.minFreeHeapBytes, health_info.largestFreeBlockBytes,
            (int)health_info.wifiRssi, health_info.wifiReconnectCount, health_info.mqttSendFailures,
            health_info.i2c0_errors, health_info.i2c1_errors,
            health_info.i2c0_lock_timeouts, health_info.i2c1_lock_timeouts, health_info.spi_errors,
            (unsigned)health_info.cpuUsagePercentCore[0], (unsigned)health_info.cpuUsagePercentCore[1], (unsigned)health_info.cpuTemperatureC,
            (unsigned)health_info.loopTimeAvg, (unsigned)health_info.loopTimeMax);
        for (size_t i = 0; i < SENSOR_DIAG_SOURCE_COUNT; i++) {
            printf(" sensor[%u]: reads=%" PRIu32 " errors=%" PRIu32 " lastUpdateAgeMs=%" PRIu32 "\n",
                   (unsigned)i, health_info.sensorDiag[i].readCount,
                   health_info.sensorDiag[i].errorCount, health_info.sensorDiag[i].lastUpdateAgeMs);
        }
    #endif
   
    #if CONFIG_MVP_HEALTH_PRINT_RUNTIME_STATS
        if ((seq % 3) == 0U) {
            memset(s_task_list_buf, 0, sizeof(s_task_list_buf));
            memset(s_runtime_stats_buf, 0, sizeof(s_runtime_stats_buf));

            vTaskList(s_task_list_buf);
            vTaskGetRunTimeStats(s_runtime_stats_buf);

            ESP_LOGI(TAG, "FreeRTOS task list:\n%s", s_task_list_buf);
            ESP_LOGI(TAG, "FreeRTOS runtime stats:\n%s", s_runtime_stats_buf);
        }
    #endif

        if (telemetry_enqueue(TELEMETRY_SOURCE_HEALTH, seq++, &health_info, sizeof(health_info)) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to enqueue SYSTEM payload (%u bytes)", (unsigned)sizeof(health_info));
        }

        vTaskDelay(pdMS_TO_TICKS(HEALTH_TASK_INTERVAL_MS));
    }
}
