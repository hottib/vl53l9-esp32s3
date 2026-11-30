/*
 * vd6283_module.c — ESP-IDF wrapper around the ST VD6283 STALS driver
 *
 * Responsibilities:
 *   1. Register the sensor on the shared I2C bus.
 *   2. Run the ST STALS_Init sequence (chip reset + OTP calibration load).
 *   3. Provide a simple single-shot read interface for the application.
 *
 * Layer diagram:
 *   vd6283_module.c  →  STALS API (VD6283.c)  →  platform.c  →  ESP-IDF I2C
 */

#include "vd6283_module.h"   /* public API, vd6283_data_t                  */
#include "platform.h"        /* vd6283_platform_t                           */
#include "STALS.h"           /* STALS_Init / STALS_Start / STALS_GetAlsValues */

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG "vd6283"

/** I2C clock speed — VD6283 supports up to 1 MHz; 400 kHz is safe default */
#define VD6283_I2C_CLK_HZ       400000U

/** Default exposure time: 100 ms (in µs). Min=1600 µs, Max=1,600,000 µs */
#define VD6283_DEFAULT_EXPO_US  100000U

/** OR-mask selecting all 6 channels: bits 0..5 */
#define VD6283_ALL_CHANNELS     (STALS_CHANNEL_1 | STALS_CHANNEL_2 | STALS_CHANNEL_3 | \
                                 STALS_CHANNEL_4 | STALS_CHANNEL_5 | STALS_CHANNEL_6)

/** Fixed hardware readout period after integration (from ST user manual, §5.1) */
#define VD6283_READOUT_MS       7U

/* -------------------------------------------------------------------------- */
/* Internal handle — definition hidden from the application                   */
/*                                                                             */
/* The public header only forward-declares "struct vd6283_module_t".          */
/* Only this .c file knows the actual layout.                                 */
/* -------------------------------------------------------------------------- */

struct vd6283_module_t {
    vd6283_platform_t  platform;      /* I2C handle — passed to STALS as pClient */
    void              *stals_handle;  /* opaque STALS driver instance             */
    uint32_t           exposure_us;   /* active exposure time in microseconds     */
};

/* -------------------------------------------------------------------------- */
/* Private helper                                                              */
/* -------------------------------------------------------------------------- */

/**
 * Convert a STALS error code to an esp_err_t.
 * STALS_NO_ERROR (0) → ESP_OK, everything else → ESP_FAIL.
 */
static inline esp_err_t stals_to_esp(STALS_ErrCode_t err)
{
    if (err == STALS_NO_ERROR) return ESP_OK;
    ESP_LOGE(TAG, "STALS error %d", (int)err);
    return ESP_FAIL;
}

/* -------------------------------------------------------------------------- */
/* Public API — init                                                           */
/* -------------------------------------------------------------------------- */

esp_err_t vd6283_module_init(i2c_master_bus_handle_t bus,
                              uint8_t i2c_addr,
                              vd6283_module_t **out_handle)
{
    if (!bus || !out_handle) return ESP_ERR_INVALID_ARG;

    /* 1. Allocate the opaque handle struct */
    vd6283_module_t *h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;

    h->exposure_us = VD6283_DEFAULT_EXPO_US;

    /* 2. Register the VD6283 on the shared I2C bus.
     *    The resulting dev_handle is stored inside our platform struct,
     *    which is what we'll pass to STALS_Init as pClient.              */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = i2c_addr,
        .scl_speed_hz    = VD6283_I2C_CLK_HZ,
    };
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &h->platform.dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add device to I2C bus: 0x%x", ret);
        free(h);
        return ret;
    }

    /* 3. Run ST's initialisation sequence.
     *    STALS_Init performs: chip ID check → soft reset → OTP read → config.
     *    pClient = &h->platform — the pointer STALS will hand back to every
     *    STALS_WrByte / STALS_RdByte call so platform.c can reach the bus.  */
    STALS_ErrCode_t stals_err = STALS_Init("VD6283", &h->platform, &h->stals_handle);
    if (stals_err != STALS_NO_ERROR) {
        ESP_LOGE(TAG, "STALS_Init failed: %d", (int)stals_err);
        i2c_master_bus_rm_device(h->platform.dev_handle);
        free(h);
        return ESP_FAIL;
    }

    /* 4. Set default exposure time.
     *    STALS_SetExposureTime rounds to the nearest supported value (multiples
     *    of 1.6 ms) and returns the actual value applied in pAppliedExpoTimeUs. */
    uint32_t applied_us = 0;
    stals_err = STALS_SetExposureTime(h->stals_handle, h->exposure_us, &applied_us);
    if (stals_err != STALS_NO_ERROR) {
        ESP_LOGE(TAG, "STALS_SetExposureTime failed: %d", (int)stals_err);
        STALS_Term(h->stals_handle);
        i2c_master_bus_rm_device(h->platform.dev_handle);
        free(h);
        return ESP_FAIL;
    }
    h->exposure_us = applied_us;   /* store the value the hardware actually uses */
    ESP_LOGI(TAG, "Initialised. Exposure: %lu µs", (unsigned long)h->exposure_us);

    *out_handle = h;
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/* Public API — read                                                           */
/* -------------------------------------------------------------------------- */

esp_err_t vd6283_module_read(vd6283_module_t *handle, vd6283_data_t *data)
{
    if (!handle || !data) return ESP_ERR_INVALID_ARG;

    /* 1. Start a single-shot integration on all 6 channels.
     *    In SINGLE_SHOT mode the hardware integrates for exactly one exposure
     *    period and then stops — no manual STALS_Stop is needed after reading. */
    STALS_ErrCode_t err = STALS_Start(handle->stals_handle,
                                       STALS_MODE_ALS_SINGLE_SHOT,
                                       VD6283_ALL_CHANNELS);
    if (err == STALS_ERROR_ALREADY_STARTED) {
        /* A previous STALS_Stop failed on I2C and left the driver in RUN
         * state — resync it, otherwise every later Start fails until reboot. */
        ESP_LOGW(TAG, "Driver stuck in RUN state, forcing stop");
        STALS_Stop(handle->stals_handle, STALS_MODE_ALS_SINGLE_SHOT);
        err = STALS_Start(handle->stals_handle,
                          STALS_MODE_ALS_SINGLE_SHOT,
                          VD6283_ALL_CHANNELS);
    }
    if (err != STALS_NO_ERROR) return stals_to_esp(err);

    /* 2. Record the tick at which Start fired, then wait out most of the
     *    integration time.  The initial wait avoids hammering the I2C bus
     *    for the full exposure period, while still accounting for any bus-
     *    contention delay on the STALS_Start write itself.                 */
    TickType_t start_tick = xTaskGetTickCount();
    vTaskDelay(pdMS_TO_TICKS(handle->exposure_us / 1000U));

    /* 3. Poll GetAlsValues until the chip signals data-ready (valid == 1).
     *
     *    is_data_ready() inside ST's driver reads VD6283_IRQ_CTRL_ST bit 1:
     *    0 = ready, 1 = still busy.  GetAlsValues returns STALS_NO_ERROR
     *    with valid=0 while busy — poll until valid=1 or timeout.
     *
     *    Timeout is 2× exposure + readout: the 2× factor absorbs I2C bus
     *    contention that can delay the actual STALS_Start write, pushing
     *    the real integration start later than our tick snapshot.          */
    struct STALS_Als_t als = {0};
    uint8_t valid = 0;
    uint32_t timeout_ms = 2U * (handle->exposure_us / 1000U) + VD6283_READOUT_MS + 50U;

    while (!valid) {
        uint32_t elapsed_ms = (uint32_t)((xTaskGetTickCount() - start_tick) * portTICK_PERIOD_MS);
        if (elapsed_ms >= timeout_ms) {
            ESP_LOGE(TAG, "GetAlsValues timed out after %lu ms", (unsigned long)elapsed_ms);
            STALS_Stop(handle->stals_handle, STALS_MODE_ALS_SINGLE_SHOT);
            return ESP_ERR_TIMEOUT;
        }

        err = STALS_GetAlsValues(handle->stals_handle,
                                  VD6283_ALL_CHANNELS,
                                  &als,
                                  &valid);
        if (err != STALS_NO_ERROR) {
            STALS_Stop(handle->stals_handle, STALS_MODE_ALS_SINGLE_SHOT);
            return stals_to_esp(err);
        }
        if (!valid) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    /* 4. Reset the driver state — required before the next STALS_Start.
     *    In single-shot mode the hardware stops itself, but the STALS driver
     *    keeps its internal state as "started" until STALS_Stop is called.
     *    Without this, every subsequent call returns STALS_ERROR_ALREADY_STARTED. */
    err = STALS_Stop(handle->stals_handle, STALS_MODE_ALS_SINGLE_SHOT);
    if (err != STALS_NO_ERROR) {
        /* Data is still valid; the next Start will resync the driver state. */
        ESP_LOGW(TAG, "STALS_Stop failed: %d", (int)err);
    }

    /* 5. Copy results. CountValue[0..5] maps to channels 1..6.
     *    Values are 16.8 fixed-point: integer count = value >> 8. */
    memcpy(data->count, als.CountValue, sizeof(data->count));
    data->valid_channels = als.Channels;

    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/* Public API — deinit                                                        */
/* -------------------------------------------------------------------------- */

void vd6283_module_deinit(vd6283_module_t *handle)
{
    if (!handle) return;

    STALS_Term(handle->stals_handle);
    i2c_master_bus_rm_device(handle->platform.dev_handle);
    free(handle);
}
