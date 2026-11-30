#include "bme690_module.h"
#include "platform.h"
#include "bme69x.h"
#include "bme69x_defs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <stdlib.h>

static const char *TAG = "bme690";

/* Heater target in forced mode: 300 °C for 100 ms is standard for IAQ */
#define HEATR_TEMP_C   300U
#define HEATR_DUR_MS   100U

/* ─── Opaque struct definition ─────────────────────────────────────────── */
struct bme690_module_t {
    bme690_platform_t   platform;     /* I2C handle — pointed to by intf_ptr  */
    struct bme69x_dev   dev;          /* Bosch device struct (function ptrs)  */
    struct bme69x_conf  conf;         /* T/P/H oversampling + filter          */
    uint16_t            heatr_dur_ms; /* stored so read() knows how long wait */
};

static esp_err_t apply_heater_conf(bme690_module_t *handle,
                                   bool enable,
                                   uint16_t heatr_temp,
                                   uint16_t heatr_dur)
{
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }

    struct bme69x_heatr_conf heatr = {
        .enable     = enable ? BME69X_ENABLE : BME69X_DISABLE,
        .heatr_temp = heatr_temp,
        .heatr_dur  = heatr_dur,
    };

    int8_t rslt = bme69x_set_heatr_conf(BME69X_FORCED_MODE, &heatr, &handle->dev);
    if (rslt != BME69X_OK) {
        ESP_LOGE(TAG, "bme69x_set_heatr_conf failed: %d", rslt);
        return ESP_FAIL;
    }

    handle->heatr_dur_ms = enable ? heatr_dur : 0U;
    return ESP_OK;
}

/* ─── Init ──────────────────────────────────────────────────────────────── */
esp_err_t bme690_module_init(i2c_master_bus_handle_t bus, uint8_t i2c_addr,
                             bme690_module_t **out_handle)
{
    bme690_module_t *h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;

    /* 1. Register the device on the I2C bus */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = i2c_addr,
        .scl_speed_hz    = 400000,
    };
    if (i2c_master_bus_add_device(bus, &dev_cfg, &h->platform.dev_handle) != ESP_OK) {
        free(h);
        return ESP_FAIL;
    }

    /*
     * 2. Wire up the Bosch driver.
     *
     *    This is the key difference from the ST / STALS pattern:
     *    Bosch stores the function pointers directly inside bme69x_dev.
     *    intf_ptr plays the same role as pClient in the VD6283 driver —
     *    it is a void* that the driver passes back to every read/write call
     *    so your HAL functions know which hardware to talk to.
     */
    h->dev.intf     = BME69X_I2C_INTF;
    h->dev.intf_ptr = &h->platform;     /* pointer to our bme690_platform_t    */
    h->dev.read     = bme690_i2c_read;
    h->dev.write    = bme690_i2c_write;
    h->dev.delay_us = bme690_delay_us;
    h->dev.amb_temp = 20;               /* rough ambient estimate for heater calc */

    /* 3. bme69x_init: reads chip ID (0x61), reads calibration from chip */
    int8_t rslt = bme69x_init(&h->dev);
    if (rslt != BME69X_OK) {
        ESP_LOGE(TAG, "bme69x_init failed: %d", rslt);
        goto err;
    }
    ESP_LOGI(TAG, "chip_id=0x%02X  variant_id=0x%02X",
             h->dev.chip_id, (unsigned)h->dev.variant_id);

    /* 4. Oversampling and IIR filter for temperature, pressure, humidity */
    h->conf.os_hum  = BME69X_OS_1X;
    h->conf.os_temp = BME69X_OS_2X;
    h->conf.os_pres = BME69X_OS_16X;
    h->conf.filter  = BME69X_FILTER_OFF;
    h->conf.odr     = BME69X_ODR_NONE; /* no continuous-mode standby needed   */
    rslt = bme69x_set_conf(&h->conf, &h->dev);
    if (rslt != BME69X_OK) {
        ESP_LOGE(TAG, "bme69x_set_conf failed: %d", rslt);
        goto err;
    }

    /* 5. Heater configuration for forced mode */
    if (apply_heater_conf(h, true, HEATR_TEMP_C, HEATR_DUR_MS) != ESP_OK) {
        goto err;
    }

    *out_handle = h;
    return ESP_OK;

err:
    i2c_master_bus_rm_device(h->platform.dev_handle);
    free(h);
    return ESP_FAIL;
}

/* ─── Read ──────────────────────────────────────────────────────────────── */
esp_err_t bme690_module_read(bme690_module_t *handle, bme690_data_t *data)
{
    /*
     * Forced mode: each call triggers exactly one T+P+H+Gas measurement.
     * After the measurement the chip returns to sleep automatically.
     *
     * Wait = TPHG measurement duration + heater duration
     *   bme69x_get_meas_dur() returns the TPHG part in microseconds.
     *   We add heatr_dur_ms on top, plus 5 ms margin.
     */
    int8_t rslt = bme69x_set_op_mode(BME69X_FORCED_MODE, &handle->dev);
    if (rslt != BME69X_OK) {
        ESP_LOGE(TAG, "set_op_mode failed: %d", rslt);
        return ESP_FAIL;
    }

    uint32_t meas_dur_us = bme69x_get_meas_dur(BME69X_FORCED_MODE, &handle->conf, &handle->dev);
    uint32_t wait_ms     = (meas_dur_us / 1000u) + handle->heatr_dur_ms + 5u;
    vTaskDelay(pdMS_TO_TICKS(wait_ms));

    struct bme69x_data bme;
    uint8_t n_data = 0;
    rslt = bme69x_get_data(BME69X_FORCED_MODE, &bme, &n_data, &handle->dev);
    if (rslt != BME69X_OK || n_data == 0) {
        ESP_LOGW(TAG, "bme69x_get_data: rslt=%d n_data=%d", rslt, n_data);
        return ESP_FAIL;
    }

    data->temperature    = bme.temperature;
    data->pressure       = bme.pressure;
    data->humidity       = bme.humidity;
    data->gas_resistance = bme.gas_resistance;
    data->gas_valid      = (bme.status & BME69X_GASM_VALID_MSK) != 0 &&
                           (bme.status & BME69X_HEAT_STAB_MSK)  != 0;
    return ESP_OK;
}

esp_err_t bme690_module_set_heater(bme690_module_t *handle,
                                   bool enable,
                                   uint16_t heatr_temp,
                                   uint16_t heatr_dur)
{
    return apply_heater_conf(handle, enable, heatr_temp, heatr_dur);
}

/* ─── Deinit ────────────────────────────────────────────────────────────── */
void bme690_module_deinit(bme690_module_t *handle)
{
    if (!handle) return;
    bme69x_set_op_mode(BME69X_SLEEP_MODE, &handle->dev);
    i2c_master_bus_rm_device(handle->platform.dev_handle);
    free(handle);
}
