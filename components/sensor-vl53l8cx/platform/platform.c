/*
 * platform.c — ESP-IDF I2C HAL implementation for the ST VL53L8CX ULD API
 *
 * The ST ULD calls exactly these five functions.  All I2C transfers use the
 * ESP-IDF v5.x new master driver (driver/i2c_master.h).
 *
 * VL53L8CX register addressing: 16-bit, big-endian, sent as the first two
 * bytes of every I2C write before the payload.
 */

#include "platform.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG                     "vl53l8cx_platform"
#define I2C_TIMEOUT_MS          500

/* -------------------------------------------------------------------------- */
/* Multi-byte read                                                             */
/* -------------------------------------------------------------------------- */

uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p,
                          uint16_t reg,
                          uint8_t *pdata,
                          uint32_t count)
{
    uint8_t addr[2] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFF)
    };

    esp_err_t ret = i2c_master_transmit_receive(
        p->dev_handle,
        addr, sizeof(addr),
        pdata, (size_t)count,
        I2C_TIMEOUT_MS
    );

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "RdMulti reg=0x%04X len=%lu err=0x%x", reg, count, ret);
        return 1;
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/* Single-byte helpers (defined after Multi so the compiler sees the          */
/* definitions before use — no forward declaration needed)                    */
/* -------------------------------------------------------------------------- */

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p, uint16_t reg, uint8_t *value)
{
    return VL53L8CX_RdMulti(p, reg, value, 1);
}

/* -------------------------------------------------------------------------- */
/* Multi-byte write                                                            */
/* -------------------------------------------------------------------------- */

uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p,
                          uint16_t reg,
                          uint8_t *pdata,
                          uint32_t count)
{
    /* Prepend the 2-byte register address to the payload in a single buffer  */
    /* so the I2C transaction is one continuous write (no STOP in between).   */
    size_t total = count + 2;
    uint8_t *buf = malloc(total);
    if (!buf) {
        ESP_LOGE(TAG, "WrMulti malloc failed (%lu bytes)", count + 2);
        return 1;
    }

    buf[0] = (uint8_t)(reg >> 8);
    buf[1] = (uint8_t)(reg & 0xFF);
    memcpy(buf + 2, pdata, count);

    esp_err_t ret = i2c_master_transmit(
        p->dev_handle,
        buf, total,
        I2C_TIMEOUT_MS
    );

    free(buf);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WrMulti reg=0x%04X len=%lu err=0x%x", reg, count, ret);
        return 1;
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/* Single-byte write helper                                                    */
/* -------------------------------------------------------------------------- */

uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p, uint16_t reg, uint8_t value)
{
    return VL53L8CX_WrMulti(p, reg, &value, 1);
}

/* -------------------------------------------------------------------------- */
/* Delay                                                                       */
/* -------------------------------------------------------------------------- */

uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p, uint32_t ms)
{
    (void)p;
    vTaskDelay(pdMS_TO_TICKS(ms));
    return 0;
}

/* -------------------------------------------------------------------------- */
/* Byte-swap helper — converts ULD firmware buffer from little to big endian  */
/* Called internally by the ULD; implementation identical to ST's reference.  */
/* -------------------------------------------------------------------------- */

void VL53L8CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    uint32_t i, tmp;
    for (i = 0; i < (uint32_t)size; i += 4) {
        tmp = ((uint32_t)buffer[i]   << 24)
            | ((uint32_t)buffer[i+1] << 16)
            | ((uint32_t)buffer[i+2] <<  8)
            | ((uint32_t)buffer[i+3]);
        memcpy(&buffer[i], &tmp, 4);
    }
}

/* -------------------------------------------------------------------------- */
/* Optional sensor reset — no dedicated reset GPIO on this board              */
/* -------------------------------------------------------------------------- */

uint8_t VL53L8CX_Reset_Sensor(VL53L8CX_Platform *p)
{
    if (p->lpn_pin == GPIO_NUM_NC) {
        return 0; /* no LPn pin — rely on ULD soft reset */
    }

    /* Toggle LPn LOW → HIGH to hard-reset the sensor */
    gpio_config_t io_cfg = {
        .pin_bit_mask  = (1ULL << p->lpn_pin),
        .mode          = GPIO_MODE_OUTPUT,
        .pull_up_en    = GPIO_PULLUP_DISABLE,
        .pull_down_en  = GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_cfg);

    gpio_set_level(p->lpn_pin, 0); /* shutdown */
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(p->lpn_pin, 1); /* wakeup   */
    vTaskDelay(pdMS_TO_TICKS(10)); /* boot time */
    return 0;
}
