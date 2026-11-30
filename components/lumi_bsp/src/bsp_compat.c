/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "lumi_bsp.h"

static const char *tag = "LUMI_BSP";

typedef struct {
    const char *hw_version;
    int min_major;
    int min_minor;
    int max_major;
    int max_minor;   // exclusive upper bound
} fw_range_t;

static bool parse_version_maj_min(const char *s, int *major, int *minor)
{
    if (s == NULL) {
        return false;
    }

    const char *p = s;
    if (*p == 'V' || *p == 'v') {
        p++;
    }

    if (sscanf(p, "%d.%d", major, minor) == 2) {
        return true;
    }

    return false;
}

static bool version_in_range(const char *fw_version, int min_major, int min_minor,
                             int max_major, int max_minor)
{
    int fw_major = 0;
    int fw_minor = 0;

    if (!parse_version_maj_min(fw_version, &fw_major, &fw_minor)) {
        return false;
    }

    if (fw_major < min_major) {
        return false;
    }
    if (fw_major == min_major && fw_minor < min_minor) {
        return false;
    }

    if (fw_major > max_major) {
        return false;
    }
    if (fw_major == max_major && fw_minor >= max_minor) {
        return false;
    }

    return true;
}

esp_err_t lumi_check_hw_sw_compatibility(void)
{
    static const fw_range_t map[] = {
        { "V0.3", 0, 0, 1, 0 }, // 0.0 <= FW < 1.0
        { "V0.4", 0, 0, 2, 0 }, // 1.0 <= FW < 2.0
    };

    if (strcmp(HARDWARE_MODEL, "LUMI_IGC") != 0) {
        ESP_LOGE(tag, "Unknown hardware model %s", HARDWARE_MODEL);
        return ESP_ERR_INVALID_ARG;
    }

    const esp_app_desc_t *app_desc = esp_app_get_description();
    const char *fw_version = app_desc->version;

    for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); ++i) {
        if (strcmp(HARDWARE_VERSION, map[i].hw_version) == 0) {
            if (version_in_range(fw_version,
                                 map[i].min_major, map[i].min_minor,
                                 map[i].max_major, map[i].max_minor)) {
                ESP_LOGI(tag, "Hardware version %s is compatible with firmware version %s",
                         HARDWARE_VERSION, fw_version);
                return ESP_OK;
            }
            ESP_LOGE(tag, "Firmware version %s is not supported on hardware %s "
                          "(supported: %d.%d <= FW < %d.%d)",
                     fw_version, HARDWARE_VERSION,
                     map[i].min_major, map[i].min_minor,
                     map[i].max_major, map[i].max_minor);
            return ESP_ERR_NOT_SUPPORTED;
        }
    }

    ESP_LOGE(tag, "Unknown hardware version %s", HARDWARE_VERSION);
    return ESP_ERR_NOT_SUPPORTED;
}