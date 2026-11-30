/*
 * Platform functions required by ST's VL53L9CX core driver (components/vl53l9_core),
 * implemented on top of steval_hal (ESP-IDF i2c_master).
 * p_dev is always a pointer to vl53l9_platform_t.
 */
#include <inttypes.h>
#include "vl53l9.h"
#include "vl53l9_platform.h"      /* ST prototypes (component include dir) */
#include "steval_hal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

static const char *TAG = "st_glue";

#define CHUNK 254U                /* same chunking as the reference platform */

static uint32_t s_ext_clock_hz = 12000000;

void st_glue_set_ext_clock(uint32_t hz) { s_ext_clock_hz = hz; }

int vl53l9_read(void *const p_dev, uint16_t address, uint8_t *p_values, uint32_t size)
{
    vl53l9_platform_t *p = (vl53l9_platform_t *)p_dev;
    for (uint32_t off = 0; off < size; off += CHUNK) {
        uint32_t n = (size - off > CHUNK) ? CHUNK : size - off;
        esp_err_t e = vl53l9_rd_multi(p, (uint16_t)(address + off), p_values + off, n);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "read 0x%04x (%" PRIu32 " B) failed: %s",
                     (unsigned)(address + off), n, esp_err_to_name(e));
            return VL53L9_ERROR_PLATFORM;
        }
    }
    return VL53L9_ERROR_NONE;
}

int vl53l9_write(void *const p_dev, uint16_t address, uint8_t *p_values, uint32_t size)
{
    vl53l9_platform_t *p = (vl53l9_platform_t *)p_dev;
    esp_err_t e = vl53l9_wr_multi(p, address, p_values, size);   /* chunks internally */
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "write 0x%04x (%" PRIu32 " B) failed: %s", (unsigned)address, size, esp_err_to_name(e));
        return VL53L9_ERROR_PLATFORM;
    }
    return VL53L9_ERROR_NONE;
}

int vl53l9_read8(void *const p_dev, uint16_t address, uint8_t *p_value)
{
    return vl53l9_read(p_dev, address, p_value, 1);
}

int vl53l9_read16(void *const p_dev, uint16_t address, uint16_t *p_value)
{
    uint8_t b[2];
    int r = vl53l9_read(p_dev, address, b, 2);
    if (r == VL53L9_ERROR_NONE) *p_value = (uint16_t)(b[0] | (b[1] << 8));
    return r;
}

int vl53l9_read32(void *const p_dev, uint16_t address, uint32_t *p_value)
{
    uint8_t b[4];
    int r = vl53l9_read(p_dev, address, b, 4);
    if (r == VL53L9_ERROR_NONE) {
        *p_value = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    }
    return r;
}

int vl53l9_write8(void *const p_dev, uint16_t address, uint8_t value)
{
    return vl53l9_write(p_dev, address, &value, 1);
}

int vl53l9_write16(void *const p_dev, uint16_t address, uint16_t value)
{
    uint8_t b[2] = { (uint8_t)value, (uint8_t)(value >> 8) };
    return vl53l9_write(p_dev, address, b, 2);
}

int vl53l9_write32(void *const p_dev, uint16_t address, uint32_t value)
{
    uint8_t b[4] = { (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24) };
    return vl53l9_write(p_dev, address, b, 4);
}

int vl53l9_wait_ms(void *const p_dev, uint32_t delay_ms)
{
    (void)p_dev;
    TickType_t t = pdMS_TO_TICKS(delay_ms);
    if (t > 0) vTaskDelay(t);
    else if (delay_ms) esp_rom_delay_us(delay_ms * 1000U);
    return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_vddio(void *const p_dev, vl53l9_vddio_t *voltage)
{
    (void)p_dev;
    *voltage = VDDIO_1V8;          /* STEVAL: IOVDD = P1V8 */
    return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_vdda(void *const p_dev, vl53l9_vdda_t *voltage)
{
    (void)p_dev;
    *voltage = VDDA_2V8;           /* STEVAL: AVDD = P2V8 */
    return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_ext_clock(void *const p_dev, uint32_t *ext_clock)
{
    (void)p_dev;
    *ext_clock = s_ext_clock_hz;
    return VL53L9_ERROR_NONE;
}
