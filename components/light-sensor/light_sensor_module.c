/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "light_sensor_module.h"
#include "bus_diagnostics.h"
#include "esp_log.h"
#include <inttypes.h>
#include <stdio.h>

// TODO: Debug with log level
#define LIGHT_DEBUG 0

/*******************************************************************************
 * Set the sample rate and threshold for light detection
 *******************************************************************************/
#define SAMPLE_RATE_MS 1000 // Example sample rate in milliseconds
#define LIGHT_THRESHOLD 300 // Example threshold value for light detection
static const uint16_t light_threshold = 150; // Example threshold value

static vd6283_data_t raw_data;

void light_sensor_task(void *arg)
{
    vd6283_module_t *s_light = (vd6283_module_t *)arg;
    uint32_t seq = 0;

    if (s_light == NULL) {
        printf("[LIGHT] Sensor handle is NULL, task exiting\n");
        vTaskDelete(NULL);
        return;
    }
    for (;;) {

        xSemaphoreTake(lumi_i2c0_mutex, portMAX_DELAY);
        esp_err_t err = vd6283_module_read(s_light, &raw_data);
        xSemaphoreGive(lumi_i2c0_mutex);

        light_data_payload data_for_database = {0};
        
        if (err == ESP_OK) {
        int sum = 0;
        for (int i = 0; i < (VD6283_NUM_CHANNELS-2); i++) {
            bool valid = (raw_data.valid_channels >> i) & 0x01;
            if (valid) {
                // CountValue ist 16.8 fixed-point: Integer-Anteil = value >> 8
                sum += raw_data.count[i] >> 8;
            }
        }

        data_for_database.light_on = (sum >= light_threshold);
        data_for_database.sum = sum;
        data_for_database.CH1_R = raw_data.count[0] >> 8;
        data_for_database.CH2_G = raw_data.count[1] >> 8;
        data_for_database.CH3_B = raw_data.count[2] >> 8;
        data_for_database.CH4_GreenX = raw_data.count[3] >> 8;
        data_for_database.CH5_Clear = raw_data.count[4] >> 8;
        data_for_database.CH6_IR = raw_data.count[5] >> 8;

            
        if (telemetry_enqueue(TELEMETRY_SOURCE_LIGHT, seq++, &data_for_database, sizeof(data_for_database)) != ESP_OK) {
            ESP_LOGW("LIGHT", "Failed to enqueue LIGHT payload (%u bytes)", (unsigned)sizeof(data_for_database));
        }

        #if LIGHT_DEBUG
        /* Channel index → human-readable colour name (CH1..CH6 per VD6283 raw_datasheet) */
        static const char *const ch_name[VD6283_NUM_CHANNELS] = {
            "Red  ", "Green", "Blue ", "GreenX", "Clear", "IR   "
        };

        printf("--- VD6283 Light [counts] ---\n");
        printf("  Sum:    %8" PRIu32 "\n", data_for_database.sum);
        printf("  Status: %s\n", (data_for_database.light_on) ? "Light On" : "Light Off");
        for (int i = 0; i < VD6283_NUM_CHANNELS; i++) {
            /* valid_channels is a bitmask: bit 0 = CH1, bit 1 = CH2, ... */
            bool valid = (raw_data.valid_channels >> i) & 0x01;
            if (valid) {
                /* CountValue is 16.8 fixed-point: integer part = value >> 8 */
                uint32_t counts = raw_data.count[i] >> 8;
                printf("  CH%d %-7s %8" PRIu32 "\n", i + 1, ch_name[i], counts);
            } else {
                printf("  CH%d %-7s     --\n", i + 1, ch_name[i]);
            }
        }
        printf("\n");
        #endif

        }
        else {
            bus_diag_i2c_error(0, err, "vd6283_module_read");
        }
       
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_RATE_MS));
    }
}

