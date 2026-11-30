#pragma once

/*
 * platform.h — ST ULD-required platform abstraction for ESP32-S3 / ESP-IDF v5.x
 *
 * The ST VL53L8CX ULD API calls the functions declared here as its only
 * hardware interface.  This file defines the VL53L8CX_Platform struct that
 * the ULD carries around and passes into every HAL call.
 *
 * ST source reference: en.STSW-IMG040 / VL53L8CX ULD API
 */

#include <stdint.h>
#include "driver/i2c_master.h"
#include "driver/gpio.h"

/**
 * Platform context carried by the ULD.
 * The ULD treats this as opaque — only platform.c and vl53l8cx_module.c touch it.
 */
typedef struct {
    /** Device handle from the ESP-IDF new I2C master driver. */
    i2c_master_dev_handle_t dev_handle;

    /**
     * 8-bit I2C write address.
     * Default: 0x52  (= 7-bit 0x29 << 1).
     * ST ULD stores this here for reference; actual addressing is done
     * by the i2c_master_dev_handle_t.
     */
    uint16_t address;

    /**
     * LPn (Low Power, active-low) GPIO.  Drive HIGH to enable the sensor,
     * LOW to put it in shutdown.  Set to GPIO_NUM_NC if not wired.
     */
    gpio_num_t lpn_pin;
} VL53L8CX_Platform;

/*
 * ULD configuration macros — required by vl53l8cx_buffers.h for memory sizing.
 * VL53L8CX_NB_TARGET_PER_ZONE: number of targets reported per zone (1–4).
 * Keep at 1 unless multi-target detection is needed (increases I2C traffic).
 */
#define VL53L8CX_NB_TARGET_PER_ZONE    4U

/* Uncomment to reduce I2C payload by disabling unneeded output fields */
// #define VL53L8CX_DISABLE_AMBIENT_PER_SPAD
// #define VL53L8CX_DISABLE_NB_SPADS_ENABLED
// #define VL53L8CX_DISABLE_NB_TARGET_DETECTED
// #define VL53L8CX_DISABLE_SIGNAL_PER_SPAD
// #define VL53L8CX_DISABLE_RANGE_SIGMA_MM
// #define VL53L8CX_DISABLE_REFLECTANCE_PERCENT
// #define VL53L8CX_DISABLE_MOTION_INDICATOR

/* --------------------------------------------------------------------------
 * HAL function declarations — implemented in platform.c
 * The ULD calls these directly; they must be declared here so the compiler
 * sees them before any call site in the vendor source files.
 * ------------------------------------------------------------------------- */

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p_platform,
                         uint16_t RegisterAddress,
                         uint8_t  *p_value);

uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p_platform,
                         uint16_t RegisterAddress,
                         uint8_t  value);

uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p_platform,
                          uint16_t RegisterAddress,
                          uint8_t  *p_values,
                          uint32_t size);

uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p_platform,
                          uint16_t RegisterAddress,
                          uint8_t  *p_values,
                          uint32_t size);

uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p_platform,
                         uint32_t TimeMs);

uint8_t VL53L8CX_Reset_Sensor(VL53L8CX_Platform *p_platform);

void    VL53L8CX_SwapBuffer(uint8_t  *buffer,
                             uint16_t  size);
