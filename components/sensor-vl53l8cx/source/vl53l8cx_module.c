/*
 * vl53l8cx_module.c — ESP-IDF wrapper around the ST VL53L8CX ULD API
 *
 * Responsibilities:
 *   1. Register the sensor on the shared I2C bus.
 *   2. Upload the ST firmware blob and configure resolution/frequency.
 *   3. Provide a simple poll/interrupt interface for the application.
 *
 * Requires the ST ULD API source files placed in ../vendor/:
 *   vl53l8cx_api.c / .h
 *   vl53l8cx_plugin_motion_indicator.c / .h  (optional)
 *   vl53l8cx_plugin_detection_thresholds.c / .h  (optional)
 *   vl53l8cx_plugin_xtalk.c / .h  (optional)
 *
 * Download: ST STSW-IMG040 (VL53L8CX Ultra Light Driver) from st.com
 */

#include "vl53l8cx_module.h"
#include "platform.h"
#include "esp_log.h"
#define TAG "vl53l8cx"

#if __has_include("vl53l8cx_api.h")
/* =========================================================================
 * Full implementation — ST ULD vendor files are present in vendor/
 * ========================================================================= */

/* ST ULD API */
#include "vl53l8cx_api.h"
#include "vl53l8cx_plugin_motion_indicator.h"
#include "vl53l8cx_plugin_detection_thresholds.h"
#include "vl53l8cx_plugin_xtalk.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

//select callibration data here
#include "tof_calib_data_pvc_klar.h"


#define TAG "vl53l8cx"

/** I2C clock speed for the VL53L8CX (max 1 MHz, recommended 400 kHz) */
#define VL53L8CX_I2C_CLK_HZ    400000

/** Number of targets the ULD reports per zone — must match platform.h */
#define TARGETS_PER_ZONE    VL53L8CX_NB_TARGET_PER_ZONE

/** Setup Macros------------------------------- */
#define RESOLUTION VL53L8CX_RESOLUTION_4X4
#define RANGING_FREQUENCY 1
#define RANGE_MODE VL53L8CX_RANGING_MODE_CONTINUOUS
#define INTEGRATION_TIME_MS 1000
#define TARGET_ORDER VL53L8CX_TARGET_ORDER_CLOSEST
#define XCALIBRATION_OFF
#define SET_XTALK_DATA 0

// TARGET PER ZONE must be set in platform.h, not here. 1-4 targets per zone are supported.

/* -------------------------------------------------------------------------- */
/* Internal handle                                                             */
/* -------------------------------------------------------------------------- */

struct vl53l8cx_module_t {
    VL53L8CX_Configuration   uld_cfg;   /* ST ULD config, contains Platform  */
    gpio_num_t               int_pin;   /* GPIO_NUM_NC = polling mode         */
    VL53L8CX_ResultsData     results;   /* Reusable results buffer            */
    uint8_t                  nb_zones;
};

/* -------------------------------------------------------------------------- */
/* Helpers                                                                     */
/* -------------------------------------------------------------------------- */

static esp_err_t uld_err_to_esp(uint8_t uld_status)
{
    return (uld_status == VL53L8CX_STATUS_OK) ? ESP_OK : ESP_FAIL;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                  */
/* -------------------------------------------------------------------------- */

esp_err_t vl53l8cx_module_init(i2c_master_bus_handle_t bus,
                                gpio_num_t lpn_pin,
                                gpio_num_t int_pin,
                                vl53l8cx_module_t **out_handle)
{
    if (!bus || !out_handle) return ESP_ERR_INVALID_ARG;

    vl53l8cx_module_t *h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;

    h->int_pin  = int_pin;
    h->nb_zones = RESOLUTION;           //VL53L8CX_RESOLUTION_8X8 or 4 for VL53L8CX_RESOLUTION_4X4

    /* --- Drive LPn HIGH so the sensor is out of shutdown before any I2C -- */
    
    h->uld_cfg.platform.lpn_pin = lpn_pin;
    if (lpn_pin != GPIO_NUM_NC) {
        gpio_config_t io_cfg = {
            .pin_bit_mask  = (1ULL << lpn_pin),
            .mode          = GPIO_MODE_OUTPUT,
            .pull_up_en    = GPIO_PULLUP_DISABLE,
            .pull_down_en  = GPIO_PULLDOWN_DISABLE,
            .intr_type     = GPIO_INTR_DISABLE,
        };
        gpio_config(&io_cfg);
        gpio_set_level(lpn_pin, 1);
        vTaskDelay(pdMS_TO_TICKS(10)); /* wait for sensor to boot */
    } else {
        ESP_LOGW(TAG, "LPn pin not configured, relying on ULD soft reset");
    }
    
    /* --- Register device on the I2C bus ----------------------------------- */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = VL53L8CX_I2C_ADDR_7BIT,
        .scl_speed_hz    = VL53L8CX_I2C_CLK_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg,
                                               &h->uld_cfg.platform.dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add device to I2C bus: 0x%x", ret);
        free(h);
        return ret;
    }
    h->uld_cfg.platform.address = (uint16_t)(VL53L8CX_I2C_ADDR_7BIT << 1);

    /* --- Optional interrupt pin ------------------------------------------- */
    if (int_pin != GPIO_NUM_NC) {
        gpio_config_t io_cfg = {
            .pin_bit_mask = (1ULL << int_pin),
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE, /* configure ISR in application */
        };
        gpio_config(&io_cfg);
    }
    else {
        ESP_LOGW(TAG, "INT pin not configured, using polling mode");
    }

    /* --- Upload ST firmware and boot the sensor --------------------------- */
    ESP_LOGI(TAG, "Uploading firmware...");
    uint8_t uld_status = vl53l8cx_init(&h->uld_cfg);
    if (uld_status != VL53L8CX_STATUS_OK) {
        ESP_LOGE(TAG, "vl53l8cx_init failed: %u", uld_status);
        i2c_master_bus_rm_device(h->uld_cfg.platform.dev_handle);
        free(h);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Firmware OK");


   

    /* --- Optional xTalk Calibration ------------   */
    #ifdef XCALIBRATION_ON
        uint8_t x_err = VL53L8CX_STATUS_OK;
        ESP_LOGI(TAG, "Calibrating Xtalk...");
        x_err = vl53l8cx_calibrate_xtalk(&h->uld_cfg, 5, 16, 600);
        if (x_err != VL53L8CX_STATUS_OK) {
            ESP_LOGE(TAG, "vl53l8cx_calibrate_xtalk failed: %u", x_err);
        }
        x_err = vl53l8cx_get_caldata_xtalk(&h->uld_cfg, xtalk_data);
        if (x_err != VL53L8CX_STATUS_OK) {
            ESP_LOGE(TAG, "vl53l8cx_get_caldata_xtalk failed: %u", x_err);
        }
        
        printf("Xtalk calibration data:\n");
        for (int i = 0; i < VL53L8CX_XTALK_BUFFER_SIZE; i++) {
            printf("%02d , ", xtalk_data[i]);
            if ((i + 1) % 16 == 0) {
                printf("\n");
            }
        }
        printf("\n");
    #endif
#if SET_XTALK_DATA
    uint8_t x_err = VL53L8CX_STATUS_OK;
    uint8_t xtalk_data_mut[VL53L8CX_XTALK_BUFFER_SIZE];
    memcpy(xtalk_data_mut, xtalk_data, sizeof(xtalk_data_mut));
    ESP_LOGI(TAG, "Applying bundled xtalk calibration data");
    x_err = vl53l8cx_set_caldata_xtalk(&h->uld_cfg, xtalk_data_mut);
        if (x_err != VL53L8CX_STATUS_OK) {
            ESP_LOGE(TAG, "vl53l8cx_set_caldata_xtalk failed: %u", x_err);
        }
#endif

    /* --- Configure resolution - frequency - integration time - other  ------------   */
    //  As the ranging frequency depends on the resolution, this function must be used before updating the ranging frequency.
    
    uld_status  = vl53l8cx_set_resolution(&h->uld_cfg, RESOLUTION); // 4x4 is default, 8x8 is the maximum resolution 
    uld_status |= vl53l8cx_set_ranging_mode(&h->uld_cfg, RANGE_MODE);
    uld_status |= vl53l8cx_set_integration_time_ms(&h->uld_cfg, INTEGRATION_TIME_MS);
    uld_status |= vl53l8cx_set_ranging_frequency_hz(&h->uld_cfg, RANGING_FREQUENCY);
    uld_status |= vl53l8cx_set_target_order(&h->uld_cfg, TARGET_ORDER);


    if (uld_status != VL53L8CX_STATUS_OK) {
        ESP_LOGE(TAG, "Configuration failed: %u", uld_status);
        i2c_master_bus_rm_device(h->uld_cfg.platform.dev_handle);
        free(h);
        return ESP_FAIL;
    }

    *out_handle = h;
    ESP_LOGI(TAG, "Init complete, %s @ %d Hz", RESOLUTION == VL53L8CX_RESOLUTION_8X8 ? "8x8" : "4x4", RANGING_FREQUENCY);
    return ESP_OK;
}

esp_err_t vl53l8cx_module_start_ranging(vl53l8cx_module_t *h)
{
    if (!h) return ESP_ERR_INVALID_ARG;
    return uld_err_to_esp(vl53l8cx_start_ranging(&h->uld_cfg));
}

esp_err_t vl53l8cx_module_stop_ranging(vl53l8cx_module_t *h)
{
    if (!h) return ESP_ERR_INVALID_ARG;
    return uld_err_to_esp(vl53l8cx_stop_ranging(&h->uld_cfg));
}

bool vl53l8cx_module_data_ready(vl53l8cx_module_t *h)
{
    if (!h) return false;
    

    /* Interrupt mode: read the active-low INT pin. */
    /* If INT never asserts (wiring/config mismatch), fall back to ULD polling. */
    if (h->int_pin != GPIO_NUM_NC) {
        if (gpio_get_level(h->int_pin) == 0) {
            return true;
        }
    }

    /* Polling mode (or fallback): ask the sensor over I2C */
    //printf("Fallback Polling for data ready...\n");
    uint8_t is_ready = 0;
    uint8_t status = vl53l8cx_check_data_ready(&h->uld_cfg, &is_ready);
    if (status != VL53L8CX_STATUS_OK) {
        ESP_LOGW(TAG, "check_data_ready failed: %u", status);
    }
    return (is_ready != 0);
}

esp_err_t vl53l8cx_module_get_data(vl53l8cx_module_t *h, vl53l8cx_data_t *data)
{
    if (!h || !data) return ESP_ERR_INVALID_ARG;

    const VL53L8CX_ResultsData *frame = NULL;
    esp_err_t ret = vl53l8cx_module_get_results_view(h, &frame);
    if (ret != ESP_OK) {
        return ret;
    }

    data->silicon_temp_degc = frame->silicon_temp_degc;
    data->nb_zones = h->nb_zones;
    for (uint8_t z = 0; z < h->nb_zones; z++) {
        data->nb_target_detected[z] = frame->nb_target_detected[z];
        data->nb_spads_enabled[z] = frame->nb_spads_enabled[z];
        for (uint8_t t = 0; t < TARGETS_PER_ZONE; t++) {
            uint8_t idx = TARGETS_PER_ZONE * z + t;
            data->distance_mm[idx] = frame->distance_mm[idx];
            data->target_status[idx] = frame->target_status[idx];
            data->signal_per_spad[idx] = frame->signal_per_spad[idx];
            data->reflectance[idx] = frame->reflectance[idx];
            data->range_sigma_mm[idx] = frame->range_sigma_mm[idx];
        }
    }

    return ESP_OK;
}

esp_err_t vl53l8cx_module_get_results_snapshot(vl53l8cx_module_t *h,
                                                VL53L8CX_ResultsData *out_results)
{
    if (!h || !out_results) return ESP_ERR_INVALID_ARG;

    uint8_t uld_status = vl53l8cx_get_ranging_data(&h->uld_cfg, &h->results);
    if (uld_status != VL53L8CX_STATUS_OK) {
        ESP_LOGE(TAG, "get_ranging_data failed: %u", uld_status);
        return ESP_FAIL;
    }

    memcpy(out_results, &h->results, sizeof(*out_results));
    return ESP_OK;
}

esp_err_t vl53l8cx_module_get_results_view(vl53l8cx_module_t *h,
                                            const VL53L8CX_ResultsData **out_results)
{
    if (!h || !out_results) return ESP_ERR_INVALID_ARG;

    uint8_t uld_status = vl53l8cx_get_ranging_data(&h->uld_cfg, &h->results);
    if (uld_status != VL53L8CX_STATUS_OK) {
        ESP_LOGE(TAG, "get_ranging_data failed: %u", uld_status);
        return ESP_FAIL;
    }

    *out_results = &h->results;
    return ESP_OK;
}

void vl53l8cx_module_delete(vl53l8cx_module_t *h)
{
    if (!h) return;
    vl53l8cx_stop_ranging(&h->uld_cfg);
    i2c_master_bus_rm_device(h->uld_cfg.platform.dev_handle);
    free(h);
}

#else  /* !__has_include("vl53l8cx_api.h") */
/* =========================================================================
 * Stub implementation — ST ULD vendor files are NOT yet in vendor/
 * All functions log a warning and return ESP_ERR_NOT_SUPPORTED.
 * Place the ST ULD files in components/sensor-vl53l8cx/vendor/ to enable.
 * ========================================================================= */

struct vl53l8cx_module_t { int unused; };

esp_err_t vl53l8cx_module_init(i2c_master_bus_handle_t bus,
                                gpio_num_t int_pin,
                                vl53l8cx_module_t **out_handle)
{
    (void)bus; (void)int_pin; (void)out_handle;
    ESP_LOGW(TAG, "ST ULD vendor files missing — see components/sensor-vl53l8cx/vendor/README.txt");
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t vl53l8cx_module_start_ranging(vl53l8cx_module_t *h)
{
    (void)h; return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t vl53l8cx_module_stop_ranging(vl53l8cx_module_t *h)
{
    (void)h; return ESP_ERR_NOT_SUPPORTED;
}

bool vl53l8cx_module_data_ready(vl53l8cx_module_t *h)
{
    (void)h; return false;
}

esp_err_t vl53l8cx_module_get_data(vl53l8cx_module_t *h, vl53l8cx_data_t *data)
{
    (void)h; (void)data; return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t vl53l8cx_module_get_results_snapshot(vl53l8cx_module_t *h,
                                                VL53L8CX_ResultsData *out_results)
{
    (void)h;
    (void)out_results;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t vl53l8cx_module_get_results_view(vl53l8cx_module_t *h,
                                            const VL53L8CX_ResultsData **out_results)
{
    (void)h;
    (void)out_results;
    return ESP_ERR_NOT_SUPPORTED;
}

void vl53l8cx_module_delete(vl53l8cx_module_t *h)
{
    (void)h;
}

#endif /* __has_include("vl53l8cx_api.h") */
