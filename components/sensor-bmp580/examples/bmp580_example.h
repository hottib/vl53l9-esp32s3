/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Simple functional test of the BMP580 driver. Prints PASS/FAIL per step.
 *
 * 1. init (polling), chip info
 * 2. forced mode: 5 reads + plausibility check
 * 3. normal mode 25 Hz with IIR: ODR check + 10 samples via data-ready
 * 4. INT pin (if int_gpio != GPIO_NUM_NC and the GPIO ISR service is installed):
 *    forced read and normal-mode samples via interrupt
 *
 * Built only with CONFIG_SENSOR_BMP580_EXAMPLE=y. Runs ~2 s.
 * The caller holds the bus mutex for the whole run.
 *
 * @return ESP_OK if all executed steps passed.
 */
esp_err_t bmp580_example_run(i2c_master_bus_handle_t bus, uint8_t i2c_addr, gpio_num_t int_gpio);

#ifdef __cplusplus
}
#endif
