/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "bmp580_example.h"

#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bmp580_module.h"

static const char *TAG = "bmp580_example";

static bool plausible(const bmp580_data_t *d)
{
    return d->temperature > -40.0f && d->temperature < 85.0f &&
           d->pressure > 30000.0f && d->pressure < 125000.0f;
}

static void result(const char *step, esp_err_t err, bool *all_ok)
{
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "[PASS] %s", step);
    } else {
        ESP_LOGE(TAG, "[FAIL] %s: %s", step, esp_err_to_name(err));
        *all_ok = false;
    }
}

/* Forced mode: n reads, each must be plausible. */
static esp_err_t test_forced(bmp580_module_t *h, int n)
{
    for (int i = 0; i < n; i++) {
        bmp580_data_t d;
        int64_t t0 = esp_timer_get_time();
        esp_err_t err = bmp580_module_read_forced(h, &d);
        int64_t dt_us = esp_timer_get_time() - t0;
        if (err != ESP_OK) {
            return err;
        }
        ESP_LOGI(TAG, "  forced %d: T = %.2f degC, p = %.2f hPa (%lld ms)", i, d.temperature,
                 d.pressure / 100.0f, dt_us / 1000);
        if (!plausible(&d)) {
            return ESP_ERR_INVALID_RESPONSE;
        }
    }
    return ESP_OK;
}

/* Normal mode: wait for n data-ready events, read each sample. */
static esp_err_t test_normal(bmp580_module_t *h, int n)
{
    bmp580_meas_config_t cfg = BMP580_MEAS_CONFIG_DEFAULT();
    cfg.iir_p = BMP580_IIR_COEF_3;
    cfg.odr   = BMP580_ODR_25_HZ;
    esp_err_t err = bmp580_module_configure(h, &cfg);
    if (err == ESP_OK) {
        err = bmp580_module_set_mode(h, BMP580_MODE_NORMAL);
    }
    if (err != ESP_OK) {
        return err;
    }

    bmp580_mode_t mode;
    if (bmp580_module_get_mode(h, &mode) == ESP_OK && mode != BMP580_MODE_NORMAL) {
        ESP_LOGE(TAG, "  mode readback %d, expected NORMAL", (int)mode);
        err = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (bmp580_module_check_odr(h) != ESP_OK) {
        ESP_LOGW(TAG, "  ODR not reachable with OSR, sensor reduced effective OSR");
    }

    float p_min = 1e9f, p_max = 0.0f;
    int64_t t_first = 0;
    for (int i = 0; i < n; i++) {
        err = bmp580_module_wait_data_ready(h, 200);   /* 25 Hz -> 40 ms period */
        if (err != ESP_OK) {
            goto out;
        }
        if (i == 0) {
            t_first = esp_timer_get_time();
        }
        bmp580_data_t d;
        err = bmp580_module_read(h, &d);
        if (err != ESP_OK) {
            goto out;
        }
        if (!plausible(&d)) {
            err = ESP_ERR_INVALID_RESPONSE;
            goto out;
        }
        p_min = d.pressure < p_min ? d.pressure : p_min;
        p_max = d.pressure > p_max ? d.pressure : p_max;
    }
    int64_t span_us = esp_timer_get_time() - t_first;
    ESP_LOGI(TAG, "  normal: %d samples, ~%.1f Hz, p spread %.2f Pa", n,
             span_us > 0 ? (n - 1) * 1e6f / (float)span_us : 0.0f, p_max - p_min);

out:
    bmp580_module_set_mode(h, BMP580_MODE_STANDBY);
    return err;
}

esp_err_t bmp580_example_run(i2c_master_bus_handle_t bus, uint8_t i2c_addr, gpio_num_t int_gpio)
{
    bool all_ok = true;
    ESP_LOGI(TAG, "===== BMP580 driver example =====");

    /* 1. Polling mode */
    bmp580_module_config_t cfg = {
        .bus          = bus,
        .i2c_addr     = i2c_addr,
        .scl_speed_hz = 400000,
        .int_gpio     = GPIO_NUM_NC,
    };
    bmp580_module_t *h = NULL;
    esp_err_t err = bmp580_module_init(&cfg, &h);
    result("init (polling)", err, &all_ok);
    if (err != ESP_OK) {
        goto done;
    }

    uint8_t chip_id, rev_id;
    bmp580_module_get_chip_info(h, &chip_id, &rev_id);
    ESP_LOGI(TAG, "  chip 0x%02X rev 0x%02X, conversion ~%lu ms", chip_id, rev_id,
             (unsigned long)bmp580_module_conversion_time_ms(h));

    /* 2. Forced mode */
    result("forced mode, 5 reads (polling)", test_forced(h, 5), &all_ok);

    /* 3. Normal mode */
    result("normal mode, 10 samples (polling)", test_normal(h, 10), &all_ok);

    /* Soft reset restores the configuration */
    result("soft reset", bmp580_module_soft_reset(h), &all_ok);
    bmp580_module_deinit(h);
    h = NULL;

    /* 4. INT pin */
    if (int_gpio == GPIO_NUM_NC) {
        ESP_LOGI(TAG, "[SKIP] INT pin: no GPIO given");
        goto done;
    }
    cfg.int_gpio = int_gpio;
    err = bmp580_module_init(&cfg, &h);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "[SKIP] INT pin: init failed (GPIO ISR service not installed yet?)");
        goto done;
    }
    result("init (INT pin)", err, &all_ok);
    if (err != ESP_OK) {
        goto done;
    }
    result("forced mode, 3 reads (INT pin)", test_forced(h, 3), &all_ok);
    result("normal mode, 10 samples (INT pin)", test_normal(h, 10), &all_ok);
    bmp580_module_deinit(h);

done:
    ESP_LOGI(TAG, "===== BMP580 example: %s =====", all_ok ? "PASS" : "FAIL");
    return all_ok ? ESP_OK : ESP_FAIL;
}
