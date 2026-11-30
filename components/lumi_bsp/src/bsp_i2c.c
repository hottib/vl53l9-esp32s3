/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "lumi_bsp.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"


SemaphoreHandle_t lumi_i2c0_mutex = NULL;
SemaphoreHandle_t lumi_i2c1_mutex = NULL;
i2c_master_bus_handle_t lumi_i2c0_bus = NULL;
i2c_master_bus_handle_t lumi_i2c1_bus = NULL;

// TODO: Check if mutex are needed or the esp can handle multible participants
void lumi_bsp_i2c_init(void)
{
    if (lumi_i2c0_mutex == NULL || lumi_i2c1_mutex == NULL) {
        lumi_i2c0_mutex = xSemaphoreCreateMutex();
        lumi_i2c1_mutex = xSemaphoreCreateMutex();

        if (lumi_i2c0_mutex == NULL || lumi_i2c1_mutex == NULL) {
            ESP_LOGE("I2C", "Failed to create mutex for I2C bus");
        }
    }

    i2c_master_bus_config_t cfg0 = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = GPIO_I2C0_SDA,
        .scl_io_num = GPIO_I2C0_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg0, &lumi_i2c0_bus));

    i2c_master_bus_config_t cfg1 = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = GPIO_I2C1_SDA,
        .scl_io_num = GPIO_I2C1_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg1, &lumi_i2c1_bus));
}