#pragma once

#include "driver/i2c_master.h"
#include "bme69x_defs.h"

/* Context struct — a pointer to this is stored in bme69x_dev.intf_ptr */
typedef struct {
    i2c_master_dev_handle_t dev_handle;
} bme690_platform_t;

/* HAL functions — assigned to bme69x_dev.read / .write / .delay_us */
BME69X_INTF_RET_TYPE bme690_i2c_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr);
BME69X_INTF_RET_TYPE bme690_i2c_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr);
void                 bme690_delay_us(uint32_t period_us, void *intf_ptr);
