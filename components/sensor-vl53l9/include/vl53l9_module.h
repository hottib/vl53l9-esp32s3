#pragma once

/*
 * vl53l9_module.h - Public API of the VL53L9CX component (STEVAL-VL53L9 on ESP32-S3)
 *
 * Wraps the ST VL53L9CX core driver v1.0.0 + FW patch (vendor/, BSD-3) on top of the
 * ESP-IDF i2c_master driver. All board / setup values come from the caller
 * (vl53l9_module_config_t, vl53l9_ranging_config_t) - nothing is read from sdkconfig.
 *
 * Typical sequence:
 *   vl53l9_module_create()      XSHUT low (sensor off), AP_CLK running, I2C device added.
 *                               No I2C traffic -> safe while another device still uses 0x29.
 *   ...move the other device away from 0x29...
 *   vl53l9_module_power_on()    XSHUT reset with the clock already running
 *   vl53l9_module_boot()        model ID, FW patch upload (32 kB) + BOOT -> STANDBY
 *   vl53l9_module_start()       binning / period / exposure, output via I2C, STREAMING
 *   vl53l9_module_read_frame()  wait FRAME_READY, read status line + distance plane, ACK
 *
 * Frame layout while streaming (UM3683):
 *   0x0028 : 100-byte status line (frame counter, temperature, error code, ...)
 *   0x1800 : distance plane, w*h u16 LE, bits 14..0 = raw distance (~mm, before ST's
 *            per-zone calibration), bit 15 = long-range flag (STEP4/5, 0 = STEPC), kept
 *   0x1800 + w*h*2 : amplitude plane, same size, u16 LE (only read if enabled)
 *   Zone (0,0) is bottom left.
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53L9_MODULE_I2C_ADDR_DEFAULT   0x29U          /* 7-bit (0x52 8-bit)         */
#define VL53L9_MODULE_MODEL_ID           0x53334C39UL   /* "S3L9"                     */
#define VL53L9_MODULE_MAX_W              54U
#define VL53L9_MODULE_MAX_H              42U
#define VL53L9_MODULE_MAX_ZONES          (VL53L9_MODULE_MAX_W * VL53L9_MODULE_MAX_H)
#define VL53L9_MODULE_STATUS_LINE_BYTES  100U
#define VL53L9_MODULE_CALIB_DATA_BYTES   2332U          /* = VL53L9_CALIB_DATA_SIZE    */

/* Supply configuration reported to the ST core (STEVAL: AVDD 2.8 V, IOVDD 1.8 V) */
#define VL53L9_MODULE_VDDA_2V8   0U
#define VL53L9_MODULE_VDDA_3V3   1U
#define VL53L9_MODULE_VDDIO_1V2  0U
#define VL53L9_MODULE_VDDIO_1V8  1U

/** Board / bus configuration. */
typedef struct {
    i2c_master_bus_handle_t bus;        /**< already created by the caller             */
    SemaphoreHandle_t       bus_mutex;  /**< optional, taken per I2C transaction        */
    uint8_t                 i2c_addr;   /**< 7-bit, normally 0x29                       */
    uint32_t                i2c_hz;     /**< <= 1 MHz                                   */

    gpio_num_t pin_xshut;               /**< required: low = HW standby                 */
    gpio_num_t pin_intr;                /**< optional input, GPIO_NUM_NC if unused      */
    gpio_num_t pin_sync;                /**< SYNC_IN, kept as high-Z input (autonomous mode), GPIO_NUM_NC if unused */
    gpio_num_t pin_apclk;               /**< AP_CLK output (or input if apclk_from_esp=false) */

    bool       apclk_from_esp;          /**< true: ESP generates AP_CLK with LEDC       */
    uint32_t   ext_clock_hz;            /**< AP_CLK frequency told to the sensor (6..27 MHz);
                                             with LEDC 10 or 20 MHz are exact            */
    int        ledc_timer;              /**< LEDC_TIMER_x used for AP_CLK               */
    int        ledc_channel;            /**< LEDC_CHANNEL_x used for AP_CLK             */

    uint8_t    vdda;                    /**< VL53L9_MODULE_VDDA_*                       */
    uint8_t    vddio;                   /**< VL53L9_MODULE_VDDIO_*                      */
} vl53l9_module_config_t;

/** Ranging profile (applied in STANDBY by vl53l9_module_start()). */
typedef struct {
    uint8_t  binning;          /**< 2=54x42, 6=18x14, 8=12x10, 24=4x4 (4, 12 cropped/untested) */
    uint32_t frame_period_ms;  /**< 10..1000                                     */
    uint16_t exposure_ms;      /**< 1..30                                        */
} vl53l9_ranging_config_t;

/** One frame. distance_mm points into driver memory, valid until the next read. */
typedef struct {
    uint32_t        frame_counter;
    int16_t         temperature_c;
    uint16_t        width;
    uint16_t        height;
    const uint16_t *distance_mm;        /**< width*height values, raw uncalibrated mm,
                                             bit 15 = long-range flag (mask 0x7FFF for mm) */
    const uint16_t *amplitude;          /**< width*height values, NULL unless enabled  */
    uint8_t         status_line[VL53L9_MODULE_STATUS_LINE_BYTES];
} vl53l9_frame_t;

typedef struct vl53l9_module vl53l9_module_t;

/**
 * @brief Configure GPIOs (XSHUT driven LOW = sensor off), start AP_CLK, add the I2C device.
 *        Does not touch the I2C bus.
 */
esp_err_t vl53l9_module_create(const vl53l9_module_config_t *cfg, vl53l9_module_t **out);

/** @brief XSHUT low: sensor in HW standby, releases its I2C address. */
void vl53l9_module_power_off(vl53l9_module_t *h);

/** @brief XSHUT low -> high reset (AP_CLK must already run). Sensor answers at 0x29 afterwards. */
void vl53l9_module_power_on(vl53l9_module_t *h);

/**
 * @brief Read model ID; if READY_TO_BOOT upload the FW patch and boot. Ends in STANDBY.
 *        A stale stream (sensor survived an ESP reset) is stopped first.
 */
esp_err_t vl53l9_module_boot(vl53l9_module_t *h);

/** @brief Apply the ranging profile, select I2C as output interface and start streaming. */
esp_err_t vl53l9_module_start(vl53l9_module_t *h, const vl53l9_ranging_config_t *rc);

/** @brief Stop streaming (back to STANDBY). */
esp_err_t vl53l9_module_stop(vl53l9_module_t *h);

/**
 * @brief Wait for FRAME_READY (polling), read status line + distance plane, ACK the frame.
 * @return ESP_OK, ESP_ERR_TIMEOUT if no frame within timeout_ms, ESP_FAIL on I2C errors.
 */
esp_err_t vl53l9_module_read_frame(vl53l9_module_t *h, uint32_t timeout_ms, vl53l9_frame_t *out);

/** @brief Also read the amplitude plane in vl53l9_module_read_frame() (default off). */
void vl53l9_module_set_read_amplitude(vl53l9_module_t *h, bool enable);

/**
 * @brief Read the OTP calibration data (VL53L9_MODULE_CALIB_DATA_BYTES bytes from 0x05CC,
 *        TN1641) into buf. Must be called in STANDBY (after boot, before start).
 */
esp_err_t vl53l9_module_get_calib_data(vl53l9_module_t *h, uint8_t *buf);

/** @brief Log FSM / command / FW / laser-driver error status (diagnostics). */
void vl53l9_module_log_status(vl53l9_module_t *h, const char *why);

/** @brief Raw-plane size for a binning value. false = unsupported binning. */
bool vl53l9_module_geometry(uint8_t binning, uint16_t *w, uint16_t *h);

#ifdef __cplusplus
}
#endif
