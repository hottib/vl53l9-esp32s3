#pragma once

/*
 * vd6283_module.h — Public API for the VD6283 ambient light sensor component
 *
 * This is the ONLY header the rest of the application should include.
 * All ST STALS types are hidden behind the opaque handle; the app only
 * sees esp_err_t return codes and the plain vd6283_data_t result struct.
 */

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Constants                                                                  */
/* -------------------------------------------------------------------------- */

/** Default 7-bit I2C address of the VD6283 */
#define VD6283_I2C_ADDR_DEFAULT   0x20U

/** Number of spectral channels the VD6283 provides */
#define VD6283_NUM_CHANNELS       6U

/* -------------------------------------------------------------------------- */
/* Data types                                                                 */
/* -------------------------------------------------------------------------- */

/**
 * Opaque sensor handle — allocated by vd6283_module_init().
 * The application never inspects the contents, only passes the pointer around.
 */
typedef struct vd6283_module_t vd6283_module_t;

/**
 * One frame of ambient-light measurement data.
 *
 * count[0..5] correspond to channels 1..6 of the VD6283:
 *   CH1 — Red
 *   CH2 — Green (visible)
 *   CH3 — Blue
 *   CH4 — Green (IR-extended)
 *   CH5 — Clear (visible)
 *   CH6 — IR
 *
 * Values are in 16.8 fixed-point format as returned by the ST driver.
 * To get integer counts: count[n] >> 8
 */
typedef struct {
    uint32_t count[VD6283_NUM_CHANNELS];  /**< Calibrated event count per channel */
    uint8_t  valid_channels;              /**< Bitmask — bit N set means count[N] is valid */
} vd6283_data_t;

/* -------------------------------------------------------------------------- */
/* API                                                                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief Initialise the VD6283 and allocate a handle.
 *
 * Registers the device on the shared I2C bus, then runs the ST STALS_Init
 * sequence (chip reset + OTP read + configuration).
 *
 * @param[in]  bus         Shared I2C master bus (already initialised by caller).
 * @param[in]  i2c_addr    7-bit I2C address. Use VD6283_I2C_ADDR_DEFAULT if
 *                         the address has not been changed.
 * @param[out] out_handle  Receives the allocated sensor handle on success.
 * @return ESP_OK on success.
 */
esp_err_t vd6283_module_init(i2c_master_bus_handle_t bus,
                              uint8_t i2c_addr,
                              vd6283_module_t **out_handle);

/**
 * @brief Perform one single-shot ALS measurement and return the results.
 *
 * Starts a single integration, waits for it to complete, reads all 6 channels.
 *
 * @param[in]  handle  Sensor handle from vd6283_module_init().
 * @param[out] data    Populated with channel counts on success.
 * @return ESP_OK on success.
 */
esp_err_t vd6283_module_read(vd6283_module_t *handle, vd6283_data_t *data);

/**
 * @brief Stop the sensor and free all resources.
 *
 * @param[in]  handle  Sensor handle to destroy. Passing NULL is a no-op.
 */
void vd6283_module_deinit(vd6283_module_t *handle);

#ifdef __cplusplus
}
#endif
