#pragma once

/*
 * vl53l8cx_module.h — Public API for the VL53L8CX component
 *
 * This is the only header the rest of the application should include.
 * It hides all ST ULD types behind an opaque handle.
 */

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include "platform.h"
#include "vl53l8cx_api.h"
#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Constants                                                                  */
/* -------------------------------------------------------------------------- */

/** Default 7-bit I2C address (0x52 in 8-bit form) */
#define VL53L8CX_I2C_ADDR_7BIT    0x29U

/** Maximum number of zones (8x8 grid) */
#define VL53L8CX_MAX_ZONES        64U

/* -------------------------------------------------------------------------- */
/* Data types                                                                 */
/* -------------------------------------------------------------------------- */

/** Opaque sensor handle — allocated by vl53l8cx_module_init() */
typedef struct vl53l8cx_module_t vl53l8cx_module_t;

/**
 * Ranging result for one complete measurement frame.
 * Only the first `nb_zones` entries of each array are valid.
 * Multiple targets per zone: index = zone * targets_per_zone + target_idx.
 */
typedef struct {
    int16_t distance_mm[(VL53L8CX_RESOLUTION_8X8 * VL53L8CX_NB_TARGET_PER_ZONE)];   /**< Distance to nearest target per zone */
    uint8_t target_status[(VL53L8CX_RESOLUTION_8X8 * VL53L8CX_NB_TARGET_PER_ZONE)];
    uint8_t nb_target_detected[VL53L8CX_MAX_ZONES];
    uint8_t reflectance[(VL53L8CX_RESOLUTION_8X8 * VL53L8CX_NB_TARGET_PER_ZONE)];
    uint32_t signal_per_spad[(VL53L8CX_MAX_ZONES * VL53L8CX_NB_TARGET_PER_ZONE)];  /**< Optional, may be disabled */
    uint16_t range_sigma_mm[(VL53L8CX_RESOLUTION_8X8 * VL53L8CX_NB_TARGET_PER_ZONE)];
    
    uint32_t nb_spads_enabled[VL53L8CX_RESOLUTION_8X8];
    int8_t silicon_temp_degc;
    uint8_t  nb_zones;                            /**< 16 (4x4) or 64 (8x8)               */

} vl53l8cx_data_t;

/* -------------------------------------------------------------------------- */
/* API                                                                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief Initialize the VL53L8CX sensor.
 *
 * Adds the device to the I2C bus, uploads the ST firmware, and configures
 * the sensor for 8x8 resolution at the default ranging frequency.
 *
 * @param[in]  bus         I2C master bus handle (already initialised by caller)
 * @param[in]  int_pin     GPIO for the sensor's interrupt output, or GPIO_NUM_NC
 *                         to poll instead.
 * @param[out] out_handle  Receives the allocated sensor handle.
 * @return ESP_OK on success.
 */
esp_err_t vl53l8cx_module_init(i2c_master_bus_handle_t bus,
                                gpio_num_t lpn_pin,
                                gpio_num_t int_pin,
                                vl53l8cx_module_t **out_handle);

/**
 * @brief Start continuous ranging.
 * @param h Sensor handle.
 */
esp_err_t vl53l8cx_module_start_ranging(vl53l8cx_module_t *h);

/**
 * @brief Stop ranging and put the sensor into low-power mode.
 * @param h Sensor handle.
 */
esp_err_t vl53l8cx_module_stop_ranging(vl53l8cx_module_t *h);

/**
 * @brief Check whether a new measurement frame is ready.
 * @param h Sensor handle.
 * @return true if data is ready to be read.
 */
bool vl53l8cx_module_data_ready(vl53l8cx_module_t *h);

/**
 * @brief Read the latest ranging data.
 *
 * Call only after vl53l8cx_module_data_ready() returns true.
 *
 * @param[in]  h    Sensor handle.
 * @param[out] data Populated with the latest frame.
 * @return ESP_OK on success.
 */
esp_err_t vl53l8cx_module_get_data(vl53l8cx_module_t *h, vl53l8cx_data_t *data);

/**
 * @brief Read one frame and copy the full ST ULD result structure.
 *
 * This is the safest API for downstream processing and cross-task handoff.
 * The caller owns @p out_results and can use it after subsequent sensor reads.
 *
 * @param[in]  h            Sensor handle.
 * @param[out] out_results  Full frame snapshot.
 * @return ESP_OK on success.
 */
esp_err_t vl53l8cx_module_get_results_snapshot(vl53l8cx_module_t *h,
                                                VL53L8CX_ResultsData *out_results);

/**
 * @brief Read one frame and return a zero-copy view into internal storage.
 *
 * The returned pointer is valid only until the next call that reads a frame
 * on the same handle (for example this function, get_data, or snapshot API).
 * Do not store it for later use or pass it across tasks without external sync.
 *
 * @param[in]  h            Sensor handle.
 * @param[out] out_results  Pointer to internal frame storage.
 * @return ESP_OK on success.
 */
esp_err_t vl53l8cx_module_get_results_view(vl53l8cx_module_t *h,
                                            const VL53L8CX_ResultsData **out_results);

/**
 * @brief Free all resources associated with the sensor handle.
 * @param h Sensor handle (may be NULL).
 */
void vl53l8cx_module_delete(vl53l8cx_module_t *h);

#ifdef __cplusplus
}
#endif
