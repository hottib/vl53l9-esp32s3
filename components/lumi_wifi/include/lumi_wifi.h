/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
* @brief Initializes the Wifi on the ESP32
* 
* @attention NVS needs to be already initialized.
* 
* @return
* - ESP_OK: Connection established
* - ESP_FAIL: Failed to connect after too many tries
* - ESP_ERR_INVALID_STATE: Invalid
*/
esp_err_t lumi_wifi_init_sta(void);

/**
* @brief Returns if the ESP is connected to an AP
* 
* @return True if connected, else false
*/
bool lumi_wifi_is_connected(void);

/**
* @brief Returns the signal strength of the Wifi connection
*
* @return 
* - Signal strength
* - -127 when failed to extract information
*/
int8_t lumi_wifi_get_rssi(void);

/**
* @brief Return the amount of reconnections to the AP
* 
* @return Number of reconnect attempts since boot
*/
uint32_t lumi_wifi_get_reconnect_count(void);

#ifdef __cplusplus
}
#endif