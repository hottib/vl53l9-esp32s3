#include "platform.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

#define I2C_TIMEOUT_MS      100
/* Bosch BME69x never writes more than ~20 bytes in one call */
#define MAX_WRITE_BUF_LEN   32

BME69X_INTF_RET_TYPE bme690_i2c_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    bme690_platform_t *p = (bme690_platform_t *)intf_ptr;
    esp_err_t ret = i2c_master_transmit_receive(p->dev_handle,
                                                &reg_addr, 1,
                                                reg_data, (size_t)length,
                                                I2C_TIMEOUT_MS);
    return (ret == ESP_OK) ? BME69X_OK : BME69X_E_COM_FAIL;
}

BME69X_INTF_RET_TYPE bme690_i2c_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    bme690_platform_t *p = (bme690_platform_t *)intf_ptr;
    /* Bosch passes reg_addr and data separately — combine into one I2C frame */
    uint8_t buf[MAX_WRITE_BUF_LEN + 1];
    buf[0] = reg_addr;
    memcpy(&buf[1], reg_data, length);
    esp_err_t ret = i2c_master_transmit(p->dev_handle, buf, length + 1, I2C_TIMEOUT_MS);
    return (ret == ESP_OK) ? BME69X_OK : BME69X_E_COM_FAIL;
}

void bme690_delay_us(uint32_t period_us, void *intf_ptr)
{
    (void)intf_ptr;
    /* Round microseconds up to the nearest millisecond for FreeRTOS */
    vTaskDelay(pdMS_TO_TICKS((period_us + 999u) / 1000u));
}
