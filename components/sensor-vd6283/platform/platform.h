#pragma once

/*
 * platform.h — VD6283 platform context definition
 *
 * ST's driver (VD6283.c) calls STALS_WrByte / STALS_RdByte with a void *pClient.
 * This struct is what pClient actually points to at runtime.
 * It is the only thing that connects the hardware-agnostic ST driver to the
 * ESP-IDF I2C master driver.
 *
 * Only platform.c and vd6283_module.c should ever include this header.
 */

#include "driver/i2c_master.h"

/**
 * Platform context passed to STALS_Init as pClient.
 * ST's driver carries it opaquely and hands it back on every HAL call.
 */
typedef struct {
    /** ESP-IDF new I2C master device handle (registered on the shared bus). */
    i2c_master_dev_handle_t dev_handle;
} vd6283_platform_t;