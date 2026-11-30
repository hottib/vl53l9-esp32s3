/*
 * platform.c — ESP-IDF I2C HAL for the ST VD6283 STALS driver
 *
 * ST's driver calls three functions declared in STALS_platform.h:
 *   STALS_WrByte         — write one byte to one register
 *   STALS_RdByte         — read one byte from one register
 *   STALS_RdMultipleBytes — read N bytes starting at one register
 *
 * The lib layer (VD6283_lib.c) additionally calls:
 *   STALS_lib_delay      — block for at least delay_ms milliseconds
 *
 * VD6283 I2C transaction layout (8-bit register addresses):
 *   Write : START | devAddr+W | regIndex | data    | STOP
 *   Read  : START | devAddr+W | regIndex | RESTART | devAddr+R | data... | STOP
 *
 * ESP-IDF's i2c_master_transmit_receive() handles the write-then-read
 * sequence atomically with a repeated START — exactly what the chip needs.
 */

#include "platform.h"        /* vd6283_platform_t                   */
#include "STALS_platform.h"  /* STALS_WrByte / STALS_RdByte decls   */
#include "STALS_lib_platform.h" /* STALS_lib_delay decl             */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG             "vd6283_platform"
#define I2C_TIMEOUT_MS  100

/* -------------------------------------------------------------------------- */
/* Write one byte to one register                                             */
/* -------------------------------------------------------------------------- */

STALS_ErrCode_t STALS_WrByte(void *pClient, uint8_t index, uint8_t data)
{
    vd6283_platform_t *p = (vd6283_platform_t *)pClient;

    /*
     * The I2C frame is two bytes: the register address followed by the value.
     * We build them in a small stack buffer so there is no heap allocation.
     */
    uint8_t buf[2] = { index, data };

    esp_err_t ret = i2c_master_transmit(p->dev_handle, buf, sizeof(buf), I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WrByte reg=0x%02X err=0x%x", index, ret);
        return STALS_ERROR_WRITE;
    }
    return STALS_NO_ERROR;
}

/* -------------------------------------------------------------------------- */
/* Read N bytes starting at one register                                      */
/* -------------------------------------------------------------------------- */

STALS_ErrCode_t STALS_RdMultipleBytes(void *pClient, uint8_t index, uint8_t *data, int nb)
{
    vd6283_platform_t *p = (vd6283_platform_t *)pClient;

    /*
     * Send the register index as a write, then read nb bytes back.
     * i2c_master_transmit_receive issues a repeated START between the
     * write and read phases — no STOP in between, as the chip requires.
     */
    esp_err_t ret = i2c_master_transmit_receive(
        p->dev_handle,
        &index, 1,          /* write phase: the register address  */
        data,   (size_t)nb, /* read phase:  nb bytes of data      */
        I2C_TIMEOUT_MS
    );
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "RdMulti reg=0x%02X len=%d err=0x%x", index, nb, ret);
        return STALS_ERROR_READ;
    }
    return STALS_NO_ERROR;
}

/* -------------------------------------------------------------------------- */
/* Read one byte — delegates to RdMultipleBytes                               */
/* -------------------------------------------------------------------------- */

STALS_ErrCode_t STALS_RdByte(void *pClient, uint8_t index, uint8_t *data)
{
    return STALS_RdMultipleBytes(pClient, index, data, 1);
}

/* -------------------------------------------------------------------------- */
/* Millisecond delay — required by VD6283_lib.c during initialisation        */
/* -------------------------------------------------------------------------- */

STALS_ErrCode_t STALS_lib_delay(uint32_t delay_ms)
{
    vTaskDelay(pdMS_TO_TICKS(delay_ms));
    return STALS_NO_ERROR;
}
