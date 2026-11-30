/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/*
 * Simple I2C bring-up test for the BMP581 pressure sensor (HW V0.4, I2C1).
 *
 * Steps:
 *   1. Scan the bus and list every device that ACKs.
 *   2. Probe the BMP581 addresses (0x46 = SDO low, 0x47 = SDO high).
 *   3. Read CHIP_ID / REV_ID and check the NVM / power-on status.
 *   4. Soft reset, trigger one forced measurement and print T / p.
 *
 * The caller must hold lumi_i2c1_mutex (or whatever mutex guards the bus).
 */

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"

#include "bmp580test.h"

static const char *TAG = "BMP580_TEST";

#define BMP5_ADDR_PRIM          0x46    // SDO -> GND
#define BMP5_ADDR_SEC           0x47    // SDO -> VDDIO

#define BMP5_REG_CHIP_ID        0x01
#define BMP5_REG_REV_ID         0x02
#define BMP5_REG_TEMP_XLSB      0x1D    // 0x1D..0x1F temperature, 0x20..0x22 pressure
#define BMP5_REG_INT_STATUS     0x27
#define BMP5_REG_STATUS         0x28
#define BMP5_REG_OSR_CONFIG     0x36
#define BMP5_REG_ODR_CONFIG     0x37
#define BMP5_REG_CMD            0x7E

#define BMP5_CHIP_ID_BMP580     0x50    // BMP580 / BMP581
#define BMP5_CHIP_ID_BMP585     0x51
#define BMP5_CMD_SOFT_RESET     0xB6

#define BMP5_STATUS_NVM_RDY     (1u << 1)
#define BMP5_STATUS_NVM_ERR     (1u << 2)
#define BMP5_INT_POR_DONE       (1u << 4)

#define BMP5_OSR_PRESS_EN       (1u << 6)
#define BMP5_PWR_MODE_STANDBY   0x00
#define BMP5_PWR_MODE_FORCED    0x02

#define I2C_TIMEOUT_MS          100
#define I2C_SPEED_HZ            400000

/* Wait at least `ms` milliseconds. With CONFIG_FREERTOS_HZ=100 a plain
 * pdMS_TO_TICKS(5) evaluates to 0 ticks (no delay at all), so round up and
 * add one tick to cover the partial tick we are currently in. */
static void delay_ms(uint32_t ms)
{
    TickType_t ticks = (ms + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS;
    vTaskDelay(ticks + 1);
}

static esp_err_t reg_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

static esp_err_t reg_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static void i2c_bus_scan(i2c_master_bus_handle_t bus)
{
    int found = 0;
    ESP_LOGI(TAG, "Scanning I2C bus...");
    for (uint16_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(bus, addr, 20) == ESP_OK) {
            ESP_LOGI(TAG, "  device found at 0x%02X", addr);
            found++;
        }
    }
    ESP_LOGI(TAG, "Scan done, %d device(s) found", found);
}

static esp_err_t bmp5_forced_measurement(i2c_master_dev_handle_t dev)
{
    // Pressure enabled, OSR x1 for T and p (fast, enough for a sanity check)
    ESP_RETURN_ON_ERROR(reg_write(dev, BMP5_REG_OSR_CONFIG, BMP5_OSR_PRESS_EN), TAG, "OSR_CONFIG write");
    // Must go through standby before switching to forced mode
    ESP_RETURN_ON_ERROR(reg_write(dev, BMP5_REG_ODR_CONFIG, BMP5_PWR_MODE_STANDBY), TAG, "ODR_CONFIG write");
    delay_ms(5);
    ESP_RETURN_ON_ERROR(reg_write(dev, BMP5_REG_ODR_CONFIG, BMP5_PWR_MODE_FORCED), TAG, "ODR_CONFIG write");
    delay_ms(10);   // conversion with OSR x1 takes ~3 ms

    uint8_t raw[6];
    ESP_RETURN_ON_ERROR(reg_read(dev, BMP5_REG_TEMP_XLSB, raw, sizeof(raw)), TAG, "data read");

    int32_t t_raw = (int32_t)(((uint32_t)raw[2] << 16) | ((uint32_t)raw[1] << 8) | raw[0]);
    if (t_raw & 0x800000) {
        t_raw |= (int32_t)0xFF000000;   // sign-extend 24-bit value
    }
    uint32_t p_raw = ((uint32_t)raw[5] << 16) | ((uint32_t)raw[4] << 8) | raw[3];

    float temp_c   = (float)t_raw / 65536.0f;
    float press_pa = (float)p_raw / 64.0f;

    ESP_LOGI(TAG, "Measurement: T = %.2f degC, p = %.2f hPa", temp_c, press_pa / 100.0f);

    if (temp_c < -40.0f || temp_c > 85.0f || press_pa < 30000.0f || press_pa > 125000.0f) {
        ESP_LOGW(TAG, "Values out of plausible range");
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

esp_err_t bmp580_i2c_test(i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "===== BMP581 I2C test =====");
    i2c_bus_scan(bus);

    // 1. Find the sensor
    uint16_t addr = 0;
    if (i2c_master_probe(bus, BMP5_ADDR_PRIM, I2C_TIMEOUT_MS) == ESP_OK) {
        addr = BMP5_ADDR_PRIM;
    } else if (i2c_master_probe(bus, BMP5_ADDR_SEC, I2C_TIMEOUT_MS) == ESP_OK) {
        addr = BMP5_ADDR_SEC;
    } else {
        ESP_LOGE(TAG, "FAIL: no ACK at 0x%02X or 0x%02X -> check wiring, pull-ups, VDD/VDDIO, CSB tied high",
                 BMP5_ADDR_PRIM, BMP5_ADDR_SEC);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "BMP581 ACKs at 0x%02X", addr);

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = I2C_SPEED_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // 2. Soft reset so we start from a known state
    reg_write(dev, BMP5_REG_CMD, BMP5_CMD_SOFT_RESET);   // device may NACK during reset
    delay_ms(5);

    // 3. Identification
    uint8_t chip_id = 0, rev_id = 0, status = 0, int_status = 0;
    ret = reg_read(dev, BMP5_REG_CHIP_ID, &chip_id, 1);
    if (ret == ESP_OK) ret = reg_read(dev, BMP5_REG_REV_ID, &rev_id, 1);
    if (ret == ESP_OK) ret = reg_read(dev, BMP5_REG_STATUS, &status, 1);
    if (ret == ESP_OK) ret = reg_read(dev, BMP5_REG_INT_STATUS, &int_status, 1);  // clear-on-read
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FAIL: register read error: %s", esp_err_to_name(ret));
        goto out;
    }

    ESP_LOGI(TAG, "CHIP_ID = 0x%02X, REV_ID = 0x%02X, STATUS = 0x%02X, INT_STATUS = 0x%02X",
             chip_id, rev_id, status, int_status);

    if (chip_id != BMP5_CHIP_ID_BMP580 && chip_id != BMP5_CHIP_ID_BMP585) {
        ESP_LOGE(TAG, "FAIL: unexpected CHIP_ID (expected 0x%02X)", BMP5_CHIP_ID_BMP580);
        ret = ESP_ERR_INVALID_RESPONSE;
        goto out;
    }
    if (!(status & BMP5_STATUS_NVM_RDY) || (status & BMP5_STATUS_NVM_ERR)) {
        ESP_LOGE(TAG, "FAIL: NVM not ready or NVM error (STATUS = 0x%02X)", status);
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (!(int_status & BMP5_INT_POR_DONE)) {
        ESP_LOGW(TAG, "POR/soft-reset-complete flag not set (INT_STATUS = 0x%02X)", int_status);
    }

    // 4. One real measurement
    ret = bmp5_forced_measurement(dev);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "PASS: BMP581 connected and working");
    } else {
        ESP_LOGE(TAG, "FAIL: measurement error: %s", esp_err_to_name(ret));
    }

out:
    i2c_master_bus_rm_device(dev);
    ESP_LOGI(TAG, "===========================");
    return ret;
}
