#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

/* I2C addresses — SDO pin low = 0x76, high = 0x77 */
#define BME690_I2C_ADDR_LOW   0x76U
#define BME690_I2C_ADDR_HIGH  0x77U

/* Opaque handle — callers only hold a pointer */
typedef struct bme690_module_t bme690_module_t;

/* Data returned by bme690_module_read() */
typedef struct {
    float temperature;    /* degrees Celsius                      */
    float pressure;       /* Pascal                               */
    float humidity;       /* % relative humidity                  */
    float gas_resistance; /* Ohm (only valid when gas_valid=true) */
    bool  gas_valid;      /* heater stable + gas measurement done */
} bme690_data_t;

/**
 * @brief  Initialise the BME690 on an existing I2C master bus.
 *
 * Registers the device, runs bme69x_init() (reads chip ID + calibration),
 * and configures default oversampling / heater settings.
 *
 * @param bus       I2C master bus handle
 * @param i2c_addr  7-bit device address (BME690_I2C_ADDR_LOW or _HIGH)
 * @param out_handle  Pointer to store the allocated module handle
 * @return ESP_OK on success
 */
esp_err_t bme690_module_init(i2c_master_bus_handle_t bus, uint8_t i2c_addr,
                             bme690_module_t **out_handle);

/**
 * @brief  Trigger one forced-mode measurement and return the result.
 *
 * Blocks for ~110 ms (TPHG measurement duration + 100 ms heater duration).
 *
 * @param handle  Handle obtained from bme690_module_init()
 * @param data    Output: temperature, pressure, humidity, gas resistance
 * @return ESP_OK on success
 */
esp_err_t bme690_module_read(bme690_module_t *handle, bme690_data_t *data);

/**
 * @brief Enable/disable gas heater configuration for forced mode.
 *
 * Set @p enable to false for fast pressure-focused reads.
 * When disabled, heater temperature and duration are ignored.
 *
 * @param handle     Handle obtained from bme690_module_init()
 * @param enable     true: enable gas heater, false: disable gas heater
 * @param heatr_temp Heater target in degC when enabled
 * @param heatr_dur  Heater duration in ms when enabled
 * @return ESP_OK on success
 */
esp_err_t bme690_module_set_heater(bme690_module_t *handle,
                                   bool enable,
                                   uint16_t heatr_temp,
                                   uint16_t heatr_dur);

/**
 * @brief  Put the sensor to sleep and free all resources.
 */
void bme690_module_deinit(bme690_module_t *handle);
