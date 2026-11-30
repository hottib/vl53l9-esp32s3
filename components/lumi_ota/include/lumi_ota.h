/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/**
 * @file lumi_ota.h
 * @brief OTA update interface
 *
 * Provides functions to initialize and manage OTA updates.
 */

#ifndef LUMI_OTA_H
#define LUMI_OTA_H
#include "esp_err.h"

/**
 * @brief Initialize OTA functionality
 *
 * This function must be called once at the beginning of app_main().
 * It creates a FreeRTOS task that periodically checks for updates.
 *
 * @attention Must have the NVS and network already initialized.
 *
 * @retval ESP_OK    Initialization successful
 * @retval ESP_FAIL  Initialization not successful
 */
esp_err_t lumi_ota_init(void);

#endif