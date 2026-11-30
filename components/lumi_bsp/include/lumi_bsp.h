/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "sdkconfig.h"
#include "driver/gpio.h"
#include "esp_err.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"



#define HARDWARE_MODEL    CONFIG_LUMI_HARDWARE_MODEL
#define HARDWARE_VERSION  CONFIG_LUMI_HARDWARE_VERSION

/* ==========================================================================
 * GPIO routing, common to all hardware revisions
 * ========================================================================== */

// I2C buses
#define GPIO_I2C1_SDA          GPIO_NUM_4 // IMU & Gas/Pressure Sensor
#define GPIO_I2C1_SCL          GPIO_NUM_5 // IMU & Gas/Pressure Sensor
#define GPIO_I2C0_SDA          GPIO_NUM_8 // Light Sensor & ToF
#define GPIO_I2C0_SCL          GPIO_NUM_9 // Light Sensor & ToF

// RADAR pins
#define PIN_XENSIV_BGT60TRXX_SPI_SCLK       GPIO_NUM_12
#define PIN_XENSIV_BGT60TRXX_SPI_MOSI       GPIO_NUM_11
#define PIN_XENSIV_BGT60TRXX_SPI_MISO       GPIO_NUM_13
#define PIN_XENSIV_BGT60TRXX_SPI_CSN        GPIO_NUM_10
#define PIN_XENSIV_BGT60TRXX_IRQ            GPIO_NUM_21
#define PIN_XENSIV_BGT60TRXX_RSTN           GPIO_NUM_14

// Light sensor
#define GPIO_LIGHT_IO1         GPIO_NUM_38

// ToF
#define GPIO_TOF_I2C_N         GPIO_NUM_35
#define GPIO_TOF_INT           GPIO_NUM_36

// IMU interrupts
#define GPIO_IMU_INT1          GPIO_NUM_17
#define GPIO_IMU_INT2          GPIO_NUM_18


/* ==========================================================================
 * GPIO routing, revision specific (selected via Kconfig "Hardware revision")
 * ========================================================================== */

#if defined(CONFIG_LUMI_HW_V0_4)
/* V0.4 REV A (lumi-igc KiCad project, ordered 03.11.2026)
 * - Native USB only (GPIO19/20 = USB D-/D+). UART0 (GPIO43/44) is used for
 *   STATUS_OUT2/3, so the console must use USB-Serial-JTAG / USB-CDC.
 * - IMU (LSM6DSOX) on I2C1 only, SPI removed.
 * - Gas sensor BME690 replaced by pressure sensor BMP580 (I2C1).
 */

// Light sensor (1V8 domain)
#define GPIO_LIGHT_IO2         GPIO_NUM_3  // LIGHT_IO2_1V8 (strapping pin!)

// ToF
#define GPIO_TOF_LPN           GPIO_NUM_47 // TOF_LPn (via level shifter)
#define GPIO_TOF_INT           GPIO_NUM_36 // TOF_INT (via level shifter)
// VL53L9 dev board breakout (J2)
#define GPIO_TOF_DEV_INT       GPIO_NUM_15
#define GPIO_TOF_DEV_XSHUT     GPIO_NUM_16
#define GPIO_TOF_DEV_AP_CLK    GPIO_NUM_41
#define GPIO_TOF_DEV_SYNC_IN   GPIO_NUM_37

// Pressure sensor (BMP580)
#define GPIO_PRESSURE_INT      GPIO_NUM_6

// Optional current sensor (J3), analog inputs
#define GPIO_CURR_SENS_V_OUT   GPIO_NUM_1  // ADC1_CH0
#define GPIO_CURR_SENS_V_REF   GPIO_NUM_2  // ADC1_CH1

// External Status (J4)
#define GPIO_STATUS_OUT1       GPIO_NUM_42
#define GPIO_STATUS_OUT2       GPIO_NUM_44 // U0RXD
#define GPIO_STATUS_OUT3       GPIO_NUM_43 // U0TXD

// More
#define PIN_LED_WHITE                    GPIO_NUM_7  // Debug LED white, for feedback
#define PIN_LED_BLUE                     GPIO_NUM_40 // Debug LED blue
#define GPIO_3V3_ANALOG_ENABLE           GPIO_NUM_39 // Power control (default on)

#elif defined(CONFIG_LUMI_HW_V0_3)
/* V0.3 / MVP V3 (April 2026) */

// Light sensor
#define GPIO_LIGHT_IO2         GPIO_NUM_1

// External Status
#define GPIO_STATUS_OUT1       GPIO_NUM_39
#define GPIO_STATUS_OUT2       GPIO_NUM_40
#define GPIO_STATUS_OUT3       GPIO_NUM_41

// More
#define PIN_LED_WHITE                    GPIO_NUM_2  // For Feedback
#define GPIO_3V3_ANALOG_ENABLE           GPIO_NUM_47 // Power control (default on)
#define GPIO_PINOUT_37                   GPIO_NUM_37 // MVP V3 GPIO Header Pin 37
#define GPIO_PINOUT_42                   GPIO_NUM_42 // MVP V3 GPIO Header Pin 42

/* IMU SPI
#define GPIO_IMU_SPI_CLK       GPIO_NUM_6
#define GPIO_IMU_SPI_MOSI      GPIO_NUM_7
#define GPIO_IMU_SPI_MISO      GPIO_NUM_15
#define GPIO_IMU_SPI_CS        GPIO_NUM_16
*/

#else
#error "lumi_bsp: no hardware revision selected (CONFIG_LUMI_HW_V0_x)"
#endif


extern SemaphoreHandle_t lumi_i2c0_mutex;
extern SemaphoreHandle_t lumi_i2c1_mutex;
extern i2c_master_bus_handle_t lumi_i2c0_bus;
extern i2c_master_bus_handle_t lumi_i2c1_bus;

void lumi_bsp_i2c_init(void);



/**
 * @brief Check whether the running firmware supports this hardware revision.
 *
 * Parses the app version from esp_app_get_description() ("[V]major.minor[...]") and checks it
 * against the supported firmware range for HARDWARE_VERSION.
 * The range is min-inclusive and max-exclusive.
 *
 * @return
 *  - ESP_OK                 Firmware is compatible with the hardware.
 *  - ESP_ERR_INVALID_ARG    HARDWARE_MODEL is not "LUMI_IGC".
 *  - ESP_ERR_NOT_SUPPORTED  Unknown hardware version, unparsable firmware
 *                           version, or firmware outside the supported range.
 */
esp_err_t lumi_check_hw_sw_compatibility(void);
