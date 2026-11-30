/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/**
 * @file bmp580_module.h
 * @brief Driver for the Bosch BMP580 / BMP581 barometric pressure sensor (I2C).
 *
 * - The sensor outputs already-compensated values, no calibration math needed.
 * - Optional data-ready interrupt pin. Without it the driver polls INT_STATUS.
 * - All waits use vTaskDelay (no busy-waiting).
 *
 * Thread safety: the driver does not lock the I2C bus. As with the other
 * sensors on I2C1, the caller holds the bus mutex (lumi_i2c1_mutex) around
 * every call. When an INT pin is used, bmp580_module_wait_data_ready() does not
 * touch the bus, so the caller may release the mutex while waiting:
 *
 *     take(mutex); bmp580_module_trigger_forced(h); give(mutex);
 *     bmp580_module_wait_data_ready(h, bmp580_module_conversion_time_ms(h) * 2 + 20);
 *     take(mutex); bmp580_module_read(h, &data); give(mutex);
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* I2C addresses: SDO pin low = 0x46, high = 0x47 (CSB must be high for I2C) */
#define BMP580_I2C_ADDR_LOW   0x46U
#define BMP580_I2C_ADDR_HIGH  0x47U

/* CHIP_ID register values */
#define BMP580_CHIP_ID_BMP580_581  0x50U
#define BMP580_CHIP_ID_BMP585      0x51U

/* Opaque handle, callers only hold a pointer */
typedef struct bmp580_module_t bmp580_module_t;

typedef enum {
    BMP580_MODE_STANDBY    = 0, /**< no conversions, config registers kept */
    BMP580_MODE_NORMAL     = 1, /**< periodic conversions at the configured ODR */
    BMP580_MODE_FORCED     = 2, /**< one conversion, then back to standby */
    BMP580_MODE_CONTINUOUS = 3, /**< back-to-back conversions, ODR ignored */
} bmp580_mode_t;

typedef enum {
    BMP580_OSR_X1 = 0, BMP580_OSR_X2, BMP580_OSR_X4, BMP580_OSR_X8,
    BMP580_OSR_X16, BMP580_OSR_X32, BMP580_OSR_X64, BMP580_OSR_X128,
} bmp580_osr_t;

typedef enum {
    BMP580_IIR_BYPASS = 0, BMP580_IIR_COEF_1, BMP580_IIR_COEF_3, BMP580_IIR_COEF_7,
    BMP580_IIR_COEF_15, BMP580_IIR_COEF_31, BMP580_IIR_COEF_63, BMP580_IIR_COEF_127,
} bmp580_iir_t;

/** Output data rate, only used in NORMAL mode. */
typedef enum {
    BMP580_ODR_240_HZ   = 0x00, BMP580_ODR_218_5_HZ = 0x01, BMP580_ODR_199_1_HZ = 0x02,
    BMP580_ODR_179_2_HZ = 0x03, BMP580_ODR_160_HZ   = 0x04, BMP580_ODR_149_3_HZ = 0x05,
    BMP580_ODR_140_HZ   = 0x06, BMP580_ODR_129_8_HZ = 0x07, BMP580_ODR_120_HZ   = 0x08,
    BMP580_ODR_110_1_HZ = 0x09, BMP580_ODR_100_2_HZ = 0x0A, BMP580_ODR_89_6_HZ  = 0x0B,
    BMP580_ODR_80_HZ    = 0x0C, BMP580_ODR_70_HZ    = 0x0D, BMP580_ODR_60_HZ    = 0x0E,
    BMP580_ODR_50_HZ    = 0x0F, BMP580_ODR_45_HZ    = 0x10, BMP580_ODR_40_HZ    = 0x11,
    BMP580_ODR_35_HZ    = 0x12, BMP580_ODR_30_HZ    = 0x13, BMP580_ODR_25_HZ    = 0x14,
    BMP580_ODR_20_HZ    = 0x15, BMP580_ODR_15_HZ    = 0x16, BMP580_ODR_10_HZ    = 0x17,
    BMP580_ODR_5_HZ     = 0x18, BMP580_ODR_4_HZ     = 0x19, BMP580_ODR_3_HZ     = 0x1A,
    BMP580_ODR_2_HZ     = 0x1B, BMP580_ODR_1_HZ     = 0x1C, BMP580_ODR_0_5_HZ   = 0x1D,
    BMP580_ODR_0_25_HZ  = 0x1E, BMP580_ODR_0_125_HZ = 0x1F,
} bmp580_odr_t;

/** Measurement configuration. Applied in standby (the driver handles that). */
typedef struct {
    bmp580_osr_t osr_t;
    bmp580_osr_t osr_p;
    bmp580_odr_t odr;        /**< NORMAL mode only */
    bmp580_iir_t iir_t;
    bmp580_iir_t iir_p;
    bool press_en;           /**< false = temperature only */
    /**
     * Reset the IIR filter at the start of every FORCED conversion.
     * true makes the IIR filter ineffective in forced mode (each sample
     * starts from scratch). Leave false to keep filtering across forced reads.
     */
    bool iir_flush_forced;
} bmp580_meas_config_t;

/** Defaults suited to floor detection: OSR_P x32, OSR_T x2, IIR off, 25 Hz. */
#define BMP580_MEAS_CONFIG_DEFAULT() {      \
    .osr_t            = BMP580_OSR_X2,      \
    .osr_p            = BMP580_OSR_X32,     \
    .odr              = BMP580_ODR_25_HZ,   \
    .iir_t            = BMP580_IIR_BYPASS,  \
    .iir_p            = BMP580_IIR_BYPASS,  \
    .press_en         = true,               \
    .iir_flush_forced = false,              \
}

/** Hardware connection. */
typedef struct {
    i2c_master_bus_handle_t bus;   /**< existing I2C master bus */
    uint8_t    i2c_addr;           /**< BMP580_I2C_ADDR_LOW / _HIGH */
    uint32_t   scl_speed_hz;       /**< 0 = 400 kHz */
    /**
     * GPIO connected to the sensor INT pin, or GPIO_NUM_NC to poll instead.
     * The GPIO ISR service must already be installed (gpio_install_isr_service);
     * the driver does not install it because other components do.
     */
    gpio_num_t int_gpio;
} bmp580_module_config_t;

/** Data returned by bmp580_module_read() / bmp580_module_read_forced(). */
typedef struct {
    float temperature;   /**< degrees Celsius */
    float pressure;      /**< Pascal (0 when press_en = false) */
} bmp580_data_t;

/**
 * @brief Add the sensor to the bus, soft-reset it, check chip ID and NVM,
 *        apply BMP580_MEAS_CONFIG_DEFAULT() and set up the INT pin.
 *        The sensor is left in STANDBY.
 *
 * @return ESP_OK, ESP_ERR_NOT_FOUND (no ACK / wrong chip ID),
 *         ESP_ERR_INVALID_STATE (power-up check failed or ISR service missing),
 *         ESP_ERR_NO_MEM, or an I2C error.
 */
esp_err_t bmp580_module_init(const bmp580_module_config_t *cfg, bmp580_module_t **out_handle);

/** @brief Put the sensor in standby, release the INT pin and free the handle. */
void bmp580_module_deinit(bmp580_module_t *handle);

/** @brief Soft reset; afterwards the current measurement / INT config is re-applied. */
esp_err_t bmp580_module_soft_reset(bmp580_module_t *handle);

/** @brief Read chip and revision ID (cached at init). Either pointer may be NULL. */
void bmp580_module_get_chip_info(const bmp580_module_t *handle, uint8_t *chip_id, uint8_t *rev_id);

/** @brief Apply a measurement config. Switches to STANDBY, call set_mode() again afterwards. */
esp_err_t bmp580_module_configure(bmp580_module_t *handle, const bmp580_meas_config_t *cfg);

/** @brief Current measurement config (as last applied). */
void bmp580_module_get_config(const bmp580_module_t *handle, bmp580_meas_config_t *cfg);

/** @brief Change power mode. Every transition goes through standby. */
esp_err_t bmp580_module_set_mode(bmp580_module_t *handle, bmp580_mode_t mode);

esp_err_t bmp580_module_get_mode(bmp580_module_t *handle, bmp580_mode_t *mode);

/**
 * @brief In NORMAL mode: check that the ODR is reachable with the chosen OSR.
 * @return ESP_OK, or ESP_ERR_INVALID_STATE if the sensor had to lower the OSR.
 */
esp_err_t bmp580_module_check_odr(bmp580_module_t *handle);

/**
 * @brief Conservative estimate of one conversion in ms for the current config.
 *        Useful to size timeouts. Exact value depends on the part; the driver
 *        always confirms completion via data-ready.
 */
uint32_t bmp580_module_conversion_time_ms(const bmp580_module_t *handle);

/** @brief Start one FORCED conversion (clears a stale data-ready first). */
esp_err_t bmp580_module_trigger_forced(bmp580_module_t *handle);

/**
 * @brief Wait for data-ready.
 *        With INT pin: blocks on a semaphore, no bus access.
 *        Without INT pin: polls INT_STATUS over I2C.
 * @return ESP_OK or ESP_ERR_TIMEOUT.
 */
esp_err_t bmp580_module_wait_data_ready(bmp580_module_t *handle, uint32_t timeout_ms);

/** @brief Read the latest temperature / pressure registers (one burst). */
esp_err_t bmp580_module_read(bmp580_module_t *handle, bmp580_data_t *data);

/** @brief trigger_forced() + wait_data_ready() + read(). Blocks ~conversion time. */
esp_err_t bmp580_module_read_forced(bmp580_module_t *handle, bmp580_data_t *data);

#ifdef __cplusplus
}
#endif
