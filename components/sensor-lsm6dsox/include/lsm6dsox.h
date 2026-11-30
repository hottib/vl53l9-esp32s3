#ifndef _LSM6DSOX_H_
#define _LSM6DSOX_H_

#include "src/lsm6dsox_reg.h"
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_master_dev_handle_t i2c_dev;
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    float temperature;
    stmdev_ctx_t ctx;
} lsm6dsox_handle_t;

/**
 * @brief Initialize the LSM6DSOX sensor with I2C interface
 * 
 * @param bus_handle The I2C bus handle
 * @param device_addr I2C device address (0x6A or 0x6B based on SA0 pin)
 * @param handle Pointer to store the sensor handle
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_init_i2c(i2c_master_bus_handle_t bus_handle, uint8_t device_addr, lsm6dsox_handle_t *handle);

/**
 * @brief Read the device ID to verify correct sensor connection
 * 
 * @param handle LSM6DSOX handle obtained from init
 * @param id Pointer to store the device ID (should be 0x6C for LSM6DSOX)
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_check_id(lsm6dsox_handle_t *handle, uint8_t *id);

/**
 * @brief Configure the sensor with default settings
 * 
 * @param handle LSM6DSOX handle
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_config_default(lsm6dsox_handle_t *handle);

/**
 * @brief Configure accelerometer with specific settings
 * 
 * @param handle LSM6DSOX handle
 * @param odr Output data rate
 * @param fs Full scale range
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_accel_config(lsm6dsox_handle_t *handle, 
                                    lsm6dsox_odr_xl_t odr, 
                                    lsm6dsox_fs_xl_t fs);

/**
 * @brief Configure gyroscope with specific settings
 * 
 * @param handle LSM6DSOX handle
 * @param odr Output data rate
 * @param fs Full scale range
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_gyro_config(lsm6dsox_handle_t *handle, 
                                   lsm6dsox_odr_g_t odr, 
                                   lsm6dsox_fs_g_t fs);

/**
 * @brief Read accelerometer data
 * 
 * @param handle LSM6DSOX handle
 * @param x_mg Pointer to store x-axis acceleration in mg
 * @param y_mg Pointer to store y-axis acceleration in mg
 * @param z_mg Pointer to store z-axis acceleration in mg
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_read_accel(lsm6dsox_handle_t *handle, 
                                  float *x_mg, float *y_mg, float *z_mg);

/**
 * @brief Read gyroscope data
 * 
 * @param handle LSM6DSOX handle
 * @param x_mdps Pointer to store x-axis angular rate in mdps
 * @param y_mdps Pointer to store y-axis angular rate in mdps
 * @param z_mdps Pointer to store z-axis angular rate in mdps
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_read_gyro(lsm6dsox_handle_t *handle, 
                                 float *x_mdps, float *y_mdps, float *z_mdps);

/**
 * @brief Read temperature data
 * 
 * @param handle LSM6DSOX handle
 * @param temp_c Pointer to store temperature in celsius
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_read_temp(lsm6dsox_handle_t *handle, float *temp_c);

/**
 * @brief Check if new accelerometer data is available
 * 
 * @param handle LSM6DSOX handle
 * @param val Pointer to store the flag (1 if data available, 0 otherwise)
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_accel_data_ready(lsm6dsox_handle_t *handle, uint8_t *val);

/**
 * @brief Check if new gyroscope data is available
 * 
 * @param handle LSM6DSOX handle
 * @param val Pointer to store the flag (1 if data available, 0 otherwise)
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_gyro_data_ready(lsm6dsox_handle_t *handle, uint8_t *val);

/**
 * @brief FIFO mode options
 */
typedef enum {
    LSM6DSOX_FIFO_BYPASS_MODE,    // FIFO disabled
    LSM6DSOX_FIFO_FIFO_MODE,      // Stops collecting when FIFO is full
    LSM6DSOX_FIFO_CONTINUOUS_MODE  // Overwrites oldest data when FIFO is full
} lsm6dsox_fifo_cfg_mode_t;

/**
 * @brief Configure FIFO mode and watermark
 * 
 * @param handle LSM6DSOX handle
 * @param mode FIFO operation mode
 * @param watermark FIFO watermark level (0-511)
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_fifo_config(lsm6dsox_handle_t *handle, 
                                   lsm6dsox_fifo_cfg_mode_t mode,
                                   uint16_t watermark);

/**
 * @brief Get number of unread samples in FIFO
 * 
 * @param handle LSM6DSOX handle
 * @param samples Pointer to store the number of samples
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_fifo_data_level(lsm6dsox_handle_t *handle, uint16_t *samples);

/**
 * @brief Read accelerometer data from FIFO
 * 
 * @param handle LSM6DSOX handle
 * @param acc_mg Array to store acceleration data in mg (size should be at least [samples][3])
 * @param samples Number of samples to read
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_fifo_read_accel(lsm6dsox_handle_t *handle, 
                                      float acc_mg[][3],
                                      uint16_t samples);

/**
 * @brief Read gyroscope data from FIFO
 * 
 * @param handle LSM6DSOX handle
 * @param gyro_mdps Array to store gyroscope data in mdps (size should be at least [samples][3])
 * @param samples Number of samples to read
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_fifo_read_gyro(lsm6dsox_handle_t *handle, 
                                     float gyro_mdps[][3],
                                     uint16_t samples);

/**
 * @brief Flush the FIFO (clear all data)
 * 
 * @param handle LSM6DSOX handle
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_fifo_flush(lsm6dsox_handle_t *handle);

/**
 * @brief Interrupt types that can be enabled on INT1 or INT2 pins
 */
typedef enum {
    LSM6DSOX_INT_DRDY_XL          = 0x01, /**< Accelerometer data ready */
    LSM6DSOX_INT_DRDY_G           = 0x02, /**< Gyroscope data ready */
    LSM6DSOX_INT_DRDY_TEMP        = 0x04, /**< Temperature data ready (only for INT2) */
    LSM6DSOX_INT_FIFO_TH          = 0x08, /**< FIFO threshold reached */
    LSM6DSOX_INT_FIFO_OVR         = 0x10, /**< FIFO overrun */
    LSM6DSOX_INT_FIFO_FULL        = 0x20, /**< FIFO full */
    LSM6DSOX_INT_FIFO_BDR         = 0x40, /**< FIFO batch counter threshold reached */
    LSM6DSOX_INT_DOUBLE_TAP       = 0x80, /**< Double-tap event */
    LSM6DSOX_INT_FF               = 0x100, /**< Free fall event */
    LSM6DSOX_INT_WAKE_UP          = 0x200, /**< Wake up event */
    LSM6DSOX_INT_SINGLE_TAP       = 0x400, /**< Single-tap event */
    LSM6DSOX_INT_6D               = 0x800, /**< 6D orientation change */
} lsm6dsox_interrupt_type_t;

/**
 * @brief Configure general interrupt control settings
 * 
 * @param handle LSM6DSOX handle
 * @param active_low Set to 1 for active-low, 0 for active-high
 * @param open_drain Set to 1 for open-drain, 0 for push-pull
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_interrupt_pin_config(lsm6dsox_handle_t *handle, 
                                          uint8_t active_low, 
                                          uint8_t open_drain);

/**
 * @brief Configure interrupts for INT1 pin
 * 
 * @param handle LSM6DSOX handle
 * @param int_types Bitwise OR of interrupt types to be enabled on INT1
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_interrupt_enable_int1(lsm6dsox_handle_t *handle, 
                                           uint32_t int_types);

/**
 * @brief Configure interrupts for INT2 pin
 * 
 * @param handle LSM6DSOX handle
 * @param int_types Bitwise OR of interrupt types to be enabled on INT2
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_interrupt_enable_int2(lsm6dsox_handle_t *handle, 
                                           uint32_t int_types);

/**
 * @brief Read the interrupt source to determine which interrupt occurred
 * 
 * @param handle LSM6DSOX handle
 * @param int_src Pointer to store interrupt source info
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_interrupt_source_get(lsm6dsox_handle_t *handle, 
                                          lsm6dsox_all_sources_t *int_src);

/**
 * @brief Power modes for LSM6DSOX
 */
typedef enum {
    LSM6DSOX_POWER_HIGH_PERFORMANCE,    /*!< Both accel and gyro in high performance mode */
    LSM6DSOX_POWER_LOW_NORMAL,          /*!< Accel in low power mode, gyro in normal mode */
    LSM6DSOX_POWER_ULTRA_LOW,           /*!< Accel in ultra-low power mode, gyro in sleep mode */
    LSM6DSOX_POWER_SUSPEND              /*!< Both sensors in lowest power state */
} lsm6dsox_power_mode_t;

/**
 * @brief Configure power mode for both accelerometer and gyroscope
 * 
 * @param handle LSM6DSOX handle
 * @param mode Power mode to set
 * @return esp_err_t ESP_OK on success, error code otherwise
 * 
 * Power consumption for different modes (typical values):
 * - HIGH_PERFORMANCE: 0.55 mA (accel) + 3.2 mA (gyro)
 * - LOW_NORMAL: 0.25 mA (accel) + 3.2 mA (gyro)
 * - ULTRA_LOW: 0.02 mA (accel) + 0.01 mA (gyro in sleep)
 * - SUSPEND: 0.02 mA (accel) + 0.01 mA (gyro in sleep), lowest ODR
 */
esp_err_t lsm6dsox_set_power_mode(lsm6dsox_handle_t *handle, 
                                      lsm6dsox_power_mode_t mode);

/**
 * @brief Get current power mode configuration
 * 
 * @param handle LSM6DSOX handle
 * @param mode Pointer to store the current power mode
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t lsm6dsox_get_power_mode(lsm6dsox_handle_t *handle, 
                                      lsm6dsox_power_mode_t *mode);

#ifdef __cplusplus
}
#endif

#endif /* _LSM6DSOX_H_ */