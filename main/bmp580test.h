/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Check that the BMP581 is reachable on the given I2C bus.
 *
 * Scans the bus, probes 0x46/0x47, checks CHIP_ID and NVM status and
 * runs one forced measurement. Results are printed to the log.
 * The caller must hold the bus mutex.
 *
 * @return ESP_OK if the sensor responded correctly, an error code otherwise.
 */
esp_err_t bmp580_i2c_test(i2c_master_bus_handle_t bus);

#ifdef __cplusplus
}
#endif
