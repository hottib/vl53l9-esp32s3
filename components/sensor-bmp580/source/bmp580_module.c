/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "bmp580_module.h"

#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"

#include "bmp580_regs.h"

static const char *TAG = "bmp580";

#define DEFAULT_SCL_SPEED_HZ  400000U
#define I2C_TIMEOUT_MS        100

/* ─── Opaque struct definition ─────────────────────────────────────────── */
struct bmp580_module_t {
    i2c_master_dev_handle_t dev;
    gpio_num_t              int_gpio;   /* GPIO_NUM_NC = polling */
    SemaphoreHandle_t       drdy_sem;   /* given by the INT ISR */
    bmp580_meas_config_t    cfg;
    uint8_t                 chip_id;
    uint8_t                 rev_id;
};

/* ─── Register helpers ─────────────────────────────────────────────────── */

static esp_err_t read_regs(bmp580_module_t *h, uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(h->dev, &reg, 1, buf, len, I2C_TIMEOUT_MS);
}

static esp_err_t read_reg(bmp580_module_t *h, uint8_t reg, uint8_t *val)
{
    return read_regs(h, reg, val, 1);
}

static esp_err_t write_reg(bmp580_module_t *h, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(h->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

/* Sleep for at least `ms` milliseconds. pdMS_TO_TICKS() truncates (5 ms -> 0
 * ticks at CONFIG_FREERTOS_HZ=100) and vTaskDelay(n) may return up to one tick
 * early, so round up and add one tick. */
static void delay_ms(uint32_t ms)
{
    TickType_t ticks = (TickType_t)((ms + portTICK_PERIOD_MS - 1U) / portTICK_PERIOD_MS);
    vTaskDelay(ticks + 1U);
}

/* Read-modify-write, skips the write when nothing changes. */
static esp_err_t update_reg(bmp580_module_t *h, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t cur;
    ESP_RETURN_ON_ERROR(read_reg(h, reg, &cur), TAG, "read 0x%02X", reg);
    uint8_t next = (uint8_t)((cur & (uint8_t)~mask) | (val & mask));
    return (next == cur) ? ESP_OK : write_reg(h, reg, next);
}

/* ─── INT pin ──────────────────────────────────────────────────────────── */

static void IRAM_ATTR drdy_isr(void *arg)
{
    bmp580_module_t *h = (bmp580_module_t *)arg;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(h->drdy_sem, &woken);
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static esp_err_t int_gpio_setup(bmp580_module_t *h)
{
    h->drdy_sem = xSemaphoreCreateBinary();
    if (h->drdy_sem == NULL) {
        return ESP_ERR_NO_MEM;
    }

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << h->int_gpio,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   /* defined level while sensor INT is off */
        .intr_type    = GPIO_INTR_POSEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio_config INT");

    esp_err_t err = gpio_isr_handler_add(h->int_gpio, drdy_isr, h);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "GPIO ISR service not installed, call gpio_install_isr_service() first "
                      "or use int_gpio = GPIO_NUM_NC");
    }
    return err;
}

static void int_gpio_release(bmp580_module_t *h)
{
    if (h->int_gpio != GPIO_NUM_NC) {
        gpio_isr_handler_remove(h->int_gpio);
        gpio_reset_pin(h->int_gpio);
    }
    if (h->drdy_sem != NULL) {
        vSemaphoreDelete(h->drdy_sem);
        h->drdy_sem = NULL;
    }
}

/* Sensor side of the INT pin: DRDY only, push-pull, active high, pulsed.
 * Pulsed mode cannot get stuck high (a latched pin that is never cleared
 * would never produce another rising edge). */
static esp_err_t int_sensor_setup(bmp580_module_t *h)
{
    /* Disable the pin while changing sources */
    ESP_RETURN_ON_ERROR(update_reg(h, BMP580_REG_INT_CONFIG, BMP580_INT_CFG_EN, 0), TAG, "INT_CONFIG");
    /* DRDY must be enabled as source in any case, otherwise the INT_STATUS
     * flag used for polling is never set. */
    ESP_RETURN_ON_ERROR(update_reg(h, BMP580_REG_INT_SOURCE, BMP580_INT_DRDY, BMP580_INT_DRDY),
                        TAG, "INT_SOURCE");
    if (h->int_gpio == GPIO_NUM_NC) {
        return ESP_OK;   /* pin stays disabled */
    }
    return update_reg(h, BMP580_REG_INT_CONFIG, BMP580_INT_CFG_MSK,
                      BMP580_INT_CFG_ACTIVE_HIGH | BMP580_INT_CFG_EN);
}

/* ─── Mode / config ────────────────────────────────────────────────────── */

esp_err_t bmp580_module_get_mode(bmp580_module_t *h, bmp580_mode_t *mode)
{
    ESP_RETURN_ON_FALSE(h && mode, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    uint8_t odr_cfg;
    ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_ODR_CONFIG, &odr_cfg), TAG, "ODR_CONFIG");
    *mode = (bmp580_mode_t)(odr_cfg & BMP580_PWR_MODE_MSK);
    return ESP_OK;
}

esp_err_t bmp580_module_set_mode(bmp580_module_t *h, bmp580_mode_t mode)
{
    ESP_RETURN_ON_FALSE(h && (unsigned)mode <= BMP580_MODE_CONTINUOUS, ESP_ERR_INVALID_ARG, TAG,
                        "invalid arg");

    uint8_t odr_cfg;
    ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_ODR_CONFIG, &odr_cfg), TAG, "ODR_CONFIG");

    /* Every transition goes through standby. Deep standby is kept disabled,
     * otherwise configuration registers are not retained. */
    if ((odr_cfg & BMP580_PWR_MODE_MSK) != BMP580_MODE_STANDBY || !(odr_cfg & BMP580_DEEP_DIS)) {
        odr_cfg = (uint8_t)((odr_cfg & (uint8_t)~BMP580_PWR_MODE_MSK) | BMP580_DEEP_DIS);
        ESP_RETURN_ON_ERROR(write_reg(h, BMP580_REG_ODR_CONFIG, odr_cfg), TAG, "standby");
        delay_ms(BMP580_STANDBY_MS);
    }
    if (mode == BMP580_MODE_STANDBY) {
        return ESP_OK;
    }
    odr_cfg = (uint8_t)((odr_cfg & (uint8_t)~BMP580_PWR_MODE_MSK) | (uint8_t)mode);
    return write_reg(h, BMP580_REG_ODR_CONFIG, odr_cfg);
}

static esp_err_t apply_config(bmp580_module_t *h, const bmp580_meas_config_t *c)
{
    /* OSR / ODR / IIR may only be changed in standby */
    ESP_RETURN_ON_ERROR(bmp580_module_set_mode(h, BMP580_MODE_STANDBY), TAG, "standby");

    uint8_t osr = (uint8_t)(((unsigned)c->osr_t << BMP580_OSR_T_POS) |
                            ((unsigned)c->osr_p << BMP580_OSR_P_POS) |
                            (c->press_en ? BMP580_OSR_PRESS_EN : 0U));
    ESP_RETURN_ON_ERROR(update_reg(h, BMP580_REG_OSR_CONFIG, BMP580_OSR_MSK, osr), TAG, "OSR_CONFIG");

    ESP_RETURN_ON_ERROR(update_reg(h, BMP580_REG_ODR_CONFIG, BMP580_ODR_MSK,
                                   (uint8_t)((unsigned)c->odr << BMP580_ODR_POS)),
                        TAG, "ODR_CONFIG");

    /* Route IIR-filtered values to the data registers when a filter is used */
    uint8_t dsp = 0;
    if (c->iir_t != BMP580_IIR_BYPASS) {
        dsp |= BMP580_DSP_SHDW_SEL_IIR_T;
    }
    if (c->iir_p != BMP580_IIR_BYPASS) {
        dsp |= BMP580_DSP_SHDW_SEL_IIR_P;
    }
    if (c->iir_flush_forced) {
        dsp |= BMP580_DSP_IIR_FLUSH_FORCED;
    }
    ESP_RETURN_ON_ERROR(update_reg(h, BMP580_REG_DSP_CONFIG, BMP580_DSP_MSK, dsp), TAG, "DSP_CONFIG");

    uint8_t iir = (uint8_t)(((unsigned)c->iir_t << BMP580_IIR_T_POS) |
                            ((unsigned)c->iir_p << BMP580_IIR_P_POS));
    ESP_RETURN_ON_ERROR(update_reg(h, BMP580_REG_DSP_IIR, BMP580_IIR_MSK, iir), TAG, "DSP_IIR");

    h->cfg = *c;
    return ESP_OK;
}

esp_err_t bmp580_module_configure(bmp580_module_t *h, const bmp580_meas_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(h && cfg, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    ESP_RETURN_ON_FALSE((unsigned)cfg->osr_t <= BMP580_OSR_X128 &&
                        (unsigned)cfg->osr_p <= BMP580_OSR_X128 &&
                        (unsigned)cfg->iir_t <= BMP580_IIR_COEF_127 &&
                        (unsigned)cfg->iir_p <= BMP580_IIR_COEF_127 &&
                        (unsigned)cfg->odr <= BMP580_ODR_0_125_HZ,
                        ESP_ERR_INVALID_ARG, TAG, "config out of range");
    return apply_config(h, cfg);
}

void bmp580_module_get_config(const bmp580_module_t *h, bmp580_meas_config_t *cfg)
{
    if (h && cfg) {
        *cfg = h->cfg;
    }
}

esp_err_t bmp580_module_check_odr(bmp580_module_t *h)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    uint8_t eff;
    ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_OSR_EFF, &eff), TAG, "OSR_EFF");
    return (eff & BMP580_OSR_EFF_ODR_VALID) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

uint32_t bmp580_module_conversion_time_ms(const bmp580_module_t *h)
{
    if (h == NULL) {
        return 0;
    }
    /* Conservative estimate: ~1 ms overhead, ~0.4 ms per temperature sample,
     * ~0.7 ms per pressure sample (x128 pressure -> ~90 ms, i.e. ~10 Hz max).
     * Completion is always confirmed via data-ready, so this only sets waits. */
    uint32_t n_t = 1U << (unsigned)h->cfg.osr_t;
    uint32_t n_p = h->cfg.press_en ? (1U << (unsigned)h->cfg.osr_p) : 0U;
    uint32_t us  = 1000U + n_t * 400U + n_p * 700U;
    return (us + 999U) / 1000U;
}

/* ─── Reset / init ─────────────────────────────────────────────────────── */

/* Soft reset + power-up check (POR flag, NVM ready, no NVM error). */
static esp_err_t reset_and_check(bmp580_module_t *h)
{
    ESP_RETURN_ON_ERROR(write_reg(h, BMP580_REG_CMD, BMP580_CMD_SOFT_RESET), TAG, "soft reset cmd");
    delay_ms(BMP580_SOFT_RESET_MS);

    uint8_t int_status = 0;
    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_INT_STATUS, &int_status), TAG, "INT_STATUS");
    ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_STATUS, &status), TAG, "STATUS");

    if (!(int_status & BMP580_INT_STATUS_POR)) {
        ESP_LOGE(TAG, "POR flag not set after reset (INT_STATUS=0x%02X)", int_status);
        return ESP_ERR_INVALID_STATE;
    }
    if (!(status & BMP580_STATUS_NVM_RDY) || (status & BMP580_STATUS_NVM_ERR)) {
        ESP_LOGE(TAG, "NVM not ready / NVM error (STATUS=0x%02X)", status);
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

esp_err_t bmp580_module_soft_reset(bmp580_module_t *h)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    ESP_RETURN_ON_ERROR(reset_and_check(h), TAG, "reset");
    bmp580_meas_config_t cfg = h->cfg;
    ESP_RETURN_ON_ERROR(apply_config(h, &cfg), TAG, "re-apply config");
    return int_sensor_setup(h);
}

esp_err_t bmp580_module_init(const bmp580_module_config_t *cfg, bmp580_module_t **out_handle)
{
    ESP_RETURN_ON_FALSE(cfg && cfg->bus && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    *out_handle = NULL;

    bmp580_module_t *h = calloc(1, sizeof(*h));
    if (h == NULL) {
        return ESP_ERR_NO_MEM;
    }
    h->int_gpio = cfg->int_gpio;

    esp_err_t ret = ESP_OK;

    /* 1. Check the sensor answers at all (clear message instead of a NACK dump) */
    if (i2c_master_probe(cfg->bus, cfg->i2c_addr, 100) != ESP_OK) {
        ESP_LOGE(TAG, "no ACK at 0x%02X (wiring, pull-ups, supply, CSB high?)", cfg->i2c_addr);
        free(h);
        return ESP_ERR_NOT_FOUND;
    }

    /* 2. Register the device on the bus */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = cfg->i2c_addr,
        .scl_speed_hz    = cfg->scl_speed_hz ? cfg->scl_speed_hz : DEFAULT_SCL_SPEED_HZ,
    };
    ret = i2c_master_bus_add_device(cfg->bus, &dev_cfg, &h->dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device: %s", esp_err_to_name(ret));
        free(h);
        return ret;
    }

    /* 3. Reset, identify, power-up check */
    ESP_GOTO_ON_ERROR(reset_and_check(h), fail, TAG, "power-up check failed");
    ESP_GOTO_ON_ERROR(read_reg(h, BMP580_REG_CHIP_ID, &h->chip_id), fail, TAG, "CHIP_ID");
    ESP_GOTO_ON_ERROR(read_reg(h, BMP580_REG_REV_ID, &h->rev_id), fail, TAG, "REV_ID");
    if (h->chip_id != BMP580_CHIP_ID_BMP580_581 && h->chip_id != BMP580_CHIP_ID_BMP585) {
        ESP_LOGE(TAG, "unexpected CHIP_ID 0x%02X", h->chip_id);
        ret = ESP_ERR_NOT_FOUND;
        goto fail;
    }

    /* 4. Default measurement config, INT pin */
    const bmp580_meas_config_t def = BMP580_MEAS_CONFIG_DEFAULT();
    ESP_GOTO_ON_ERROR(apply_config(h, &def), fail, TAG, "default config");
    if (h->int_gpio != GPIO_NUM_NC) {
        ESP_GOTO_ON_ERROR(int_gpio_setup(h), fail, TAG, "INT GPIO");
    }
    ESP_GOTO_ON_ERROR(int_sensor_setup(h), fail, TAG, "INT config");

    ESP_LOGI(TAG, "BMP58x at 0x%02X: chip 0x%02X rev 0x%02X, %s", cfg->i2c_addr, h->chip_id,
             h->rev_id, h->int_gpio != GPIO_NUM_NC ? "INT pin" : "polling");
    *out_handle = h;
    return ESP_OK;

fail:
    int_gpio_release(h);
    i2c_master_bus_rm_device(h->dev);
    free(h);
    return ret;
}

void bmp580_module_deinit(bmp580_module_t *h)
{
    if (h == NULL) {
        return;
    }
    (void)bmp580_module_set_mode(h, BMP580_MODE_STANDBY);
    (void)update_reg(h, BMP580_REG_INT_CONFIG, BMP580_INT_CFG_EN, 0);
    int_gpio_release(h);
    i2c_master_bus_rm_device(h->dev);
    free(h);
}

void bmp580_module_get_chip_info(const bmp580_module_t *h, uint8_t *chip_id, uint8_t *rev_id)
{
    if (h == NULL) {
        return;
    }
    if (chip_id) {
        *chip_id = h->chip_id;
    }
    if (rev_id) {
        *rev_id = h->rev_id;
    }
}

/* ─── Measurement ──────────────────────────────────────────────────────── */

esp_err_t bmp580_module_trigger_forced(bmp580_module_t *h)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    uint8_t status;
    /* Clear a stale data-ready flag / ISR event before starting */
    ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_INT_STATUS, &status), TAG, "INT_STATUS");
    if (h->drdy_sem) {
        xSemaphoreTake(h->drdy_sem, 0);
    }
    return bmp580_module_set_mode(h, BMP580_MODE_FORCED);
}

esp_err_t bmp580_module_wait_data_ready(bmp580_module_t *h, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "invalid arg");

    if (h->drdy_sem) {
        TickType_t ticks = (TickType_t)((timeout_ms + portTICK_PERIOD_MS - 1U) / portTICK_PERIOD_MS) + 1U;
        return xSemaphoreTake(h->drdy_sem, ticks) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
    }

    /* Polling: reading INT_STATUS clears it, so each DRDY is seen once */
    const TickType_t start = xTaskGetTickCount();
    const TickType_t limit = pdMS_TO_TICKS(timeout_ms) + 1U;
    for (;;) {
        uint8_t status;
        ESP_RETURN_ON_ERROR(read_reg(h, BMP580_REG_INT_STATUS, &status), TAG, "INT_STATUS");
        if (status & BMP580_INT_DRDY) {
            return ESP_OK;
        }
        if ((xTaskGetTickCount() - start) > limit) {
            return ESP_ERR_TIMEOUT;
        }
        delay_ms(1);
    }
}

esp_err_t bmp580_module_read(bmp580_module_t *h, bmp580_data_t *data)
{
    ESP_RETURN_ON_FALSE(h && data, ESP_ERR_INVALID_ARG, TAG, "invalid arg");

    /* One burst keeps temperature and pressure from the same conversion */
    uint8_t raw[6];
    ESP_RETURN_ON_ERROR(read_regs(h, BMP580_REG_TEMP_DATA_XLSB, raw, sizeof(raw)),
                        TAG, "data read");

    uint32_t t = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) | ((uint32_t)raw[2] << 16);
    if (t & 0x00800000U) {
        t |= 0xFF000000U;   /* sign-extend 24 -> 32 bit */
    }
    uint32_t p = (uint32_t)raw[3] | ((uint32_t)raw[4] << 8) | ((uint32_t)raw[5] << 16);

    data->temperature = (float)(int32_t)t / 65536.0f;              /* degC = raw / 2^16 */
    data->pressure    = h->cfg.press_en ? (float)p / 64.0f : 0.0f; /* Pa   = raw / 2^6  */
    return ESP_OK;
}

esp_err_t bmp580_module_read_forced(bmp580_module_t *h, bmp580_data_t *data)
{
    ESP_RETURN_ON_FALSE(h && data, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    ESP_RETURN_ON_ERROR(bmp580_module_trigger_forced(h), TAG, "trigger");

    const uint32_t conv_ms = bmp580_module_conversion_time_ms(h);
    if (h->drdy_sem == NULL) {
        /* Sleep through the conversion instead of polling the bus meanwhile */
        delay_ms(conv_ms);
    }
    esp_err_t err = bmp580_module_wait_data_ready(h, conv_ms * 2U + 20U);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "forced conversion timeout");
        return err;
    }
    return bmp580_module_read(h, data);
}
