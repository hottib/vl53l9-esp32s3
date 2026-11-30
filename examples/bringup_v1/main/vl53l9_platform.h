/*
 * Minimal platform layer for VL53L9CX on ESP32-S3 (ESP-IDF >= 5.2, new i2c_master API).
 * Kept close to the shape ST drivers expect (RdMulti/WrMulti/WaitMs), so the
 * X-CUBE-53L9A1 core driver can later be ported on top of it.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;      /* VL53L9CX @ 0x29 */
    i2c_master_dev_handle_t eeprom;   /* M24C64  @ 0x55 */
    int pin_xshut;
    int pin_intr;
    int pin_sync;
    int pin_apclk;
} vl53l9_platform_t;

esp_err_t vl53l9_platform_init(vl53l9_platform_t *p);

/* XSHUT: 0 = HW standby, 1 = enabled */
void vl53l9_set_xshut(vl53l9_platform_t *p, int level);

/* Raw register access (16-bit BE index, data as-is on the wire = little endian) */
esp_err_t vl53l9_wr_multi(vl53l9_platform_t *p, uint16_t reg, const uint8_t *data, size_t len);
esp_err_t vl53l9_rd_multi(vl53l9_platform_t *p, uint16_t reg, uint8_t *data, size_t len);

esp_err_t vl53l9_wr_u8 (vl53l9_platform_t *p, uint16_t reg, uint8_t v);
esp_err_t vl53l9_wr_u32(vl53l9_platform_t *p, uint16_t reg, uint32_t v);
esp_err_t vl53l9_rd_u8 (vl53l9_platform_t *p, uint16_t reg, uint8_t *v);
esp_err_t vl53l9_rd_u32(vl53l9_platform_t *p, uint16_t reg, uint32_t *v);

/* Write COMMAND and poll until the FW clears it. Returns COMMAND_ERROR in *cmd_err. */
esp_err_t vl53l9_command(vl53l9_platform_t *p, uint8_t cmd, uint32_t timeout_ms, uint8_t *cmd_err);

/* Read from the on-board EEPROM (bus sanity check, independent of XSHUT) */
esp_err_t steval_eeprom_read(vl53l9_platform_t *p, uint16_t addr, uint8_t *data, size_t len);

/* Measure the frequency on the AP_CLK pin (only if AP_CLK comes from the on-board oscillator) */
uint32_t vl53l9_measure_apclk_hz(vl53l9_platform_t *p);

/* Number of INTR edges seen since boot */
uint32_t vl53l9_intr_count(void);
