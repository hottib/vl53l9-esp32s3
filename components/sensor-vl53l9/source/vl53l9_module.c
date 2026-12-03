/*
 * vl53l9_module.c - VL53L9CX (STEVAL-VL53L9) driver for ESP-IDF
 *
 *   1. ESP platform layer: XSHUT / INTR GPIO, AP_CLK via LEDC, I2C register access
 *   2. ST platform functions required by vendor/vl53l9.c (vl53l9_read/write/...)
 *   3. Module API (boot, start, read_frame) - same flow as the VL53L9onESP project
 *
 * I2C framing (DS14879 4.1): 16-bit register index big endian, data little endian,
 * no repeated start on the same register -> index write, STOP, then read.
 */
#include "vl53l9_module.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#include "vl53l9.h"            /* ST core (vendor/, private) */
#include "vl53l9_platform.h"   /* ST platform prototypes, implemented below */

static const char *TAG = "vl53l9";

/* ------------------------------------------------------------------ */
/* Registers used directly (UM3683 / DS14879)                          */
/* ------------------------------------------------------------------ */
#define REG_PATCH_REVISION   0x000C   /* u16 */
#define REG_STATUS_LINE      0x0028   /* 100 B while streaming */
#define REG_SYSTEM_FSM       0x008C   /* u8 */
#define REG_FRAME_READY      0x008E   /* u8, bit0 */
#define REG_FINAL_SIZE       0x0090   /* u32: [15:8] width, [23:16] height */
#define REG_COMMAND          0x0400   /* u8, reads 0 when executed */
#define DISTANCE_PLANE       0x1800

#define FSM_READY_TO_BOOT    1
#define FSM_STANDBY          2
#define FSM_STREAMING        3

#define CMD_ACK_FRAME        6
#define CMD_FAST_CLOCK       7

#define I2C_TIMEOUT_MS       100
#define MUTEX_TIMEOUT_MS     1000
#define RD_CHUNK             254U     /* read chunking as in the reference platform */
#define WR_CHUNK             64U      /* register writes larger than this are split */

struct vl53l9_module {
    vl53l9_module_config_t  cfg;
    i2c_master_dev_handle_t dev;
    uint8_t                 binning;
    uint16_t                width;
    uint16_t                height;
    uint32_t                frame_period_ms;
    bool                    read_amplitude;
    uint16_t                plane[VL53L9_MODULE_MAX_ZONES];
    uint16_t                amp[VL53L9_MODULE_MAX_ZONES];
};

/* ================================================================== */
/* 1. ESP platform layer                                               */
/* ================================================================== */

static bool bus_lock(vl53l9_module_t *h)
{
    if (!h->cfg.bus_mutex) return true;
    return xSemaphoreTake(h->cfg.bus_mutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE;
}

static void bus_unlock(vl53l9_module_t *h)
{
    if (h->cfg.bus_mutex) xSemaphoreGive(h->cfg.bus_mutex);
}

static esp_err_t hal_wr(vl53l9_module_t *h, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[2 + WR_CHUNK];
    while (len) {
        size_t n = len > WR_CHUNK ? WR_CHUNK : len;
        buf[0] = (uint8_t)(reg >> 8);
        buf[1] = (uint8_t)(reg & 0xFF);
        memcpy(&buf[2], data, n);
        if (!bus_lock(h)) return ESP_ERR_TIMEOUT;
        esp_err_t err = i2c_master_transmit(h->dev, buf, n + 2, I2C_TIMEOUT_MS);
        bus_unlock(h);
        if (err != ESP_OK) return err;
        reg += n; data += n; len -= n;
    }
    return ESP_OK;
}

static esp_err_t hal_rd(vl53l9_module_t *h, uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t idx[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };
    if (!bus_lock(h)) return ESP_ERR_TIMEOUT;
    esp_err_t err = i2c_master_transmit(h->dev, idx, 2, I2C_TIMEOUT_MS);   /* + STOP */
    if (err == ESP_OK) err = i2c_master_receive(h->dev, data, len, I2C_TIMEOUT_MS);
    bus_unlock(h);
    return err;
}

static esp_err_t apclk_start_ledc(const vl53l9_module_config_t *c)
{
    /* APB 80 MHz, 1-bit resolution -> f = 80 MHz / (2 * div): 10 and 20 MHz are exact */
    ledc_timer_config_t t = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_1_BIT,
        .timer_num       = (ledc_timer_t)c->ledc_timer,
        .freq_hz         = c->ext_clock_hz,
        .clk_cfg         = LEDC_USE_APB_CLK,
    };
    esp_err_t err = ledc_timer_config(&t);
    if (err != ESP_OK) return err;

    ledc_channel_config_t ch = {
        .gpio_num   = c->pin_apclk,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = (ledc_channel_t)c->ledc_channel,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = (ledc_timer_t)c->ledc_timer,
        .duty       = 1,            /* 50 % at 1-bit resolution */
        .hpoint     = 0,
    };
    return ledc_channel_config(&ch);
}

/* ================================================================== */
/* 2. ST platform functions (p_dev = vl53l9_module_t *)                */
/* ================================================================== */

int vl53l9_read(void *const p_dev, uint16_t address, uint8_t *p_values, uint32_t size)
{
    vl53l9_module_t *h = (vl53l9_module_t *)p_dev;
    for (uint32_t off = 0; off < size; off += RD_CHUNK) {
        uint32_t n = (size - off > RD_CHUNK) ? RD_CHUNK : size - off;
        esp_err_t e = hal_rd(h, (uint16_t)(address + off), p_values + off, n);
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
    esp_err_t e = hal_wr((vl53l9_module_t *)p_dev, address, p_values, size);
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
    else if (delay_ms) esp_rom_delay_us(delay_ms * 1000U);   /* below one tick */
    return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_vddio(void *const p_dev, vl53l9_vddio_t *voltage)
{
    *voltage = (vl53l9_vddio_t)((vl53l9_module_t *)p_dev)->cfg.vddio;
    return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_vdda(void *const p_dev, vl53l9_vdda_t *voltage)
{
    *voltage = (vl53l9_vdda_t)((vl53l9_module_t *)p_dev)->cfg.vdda;
    return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_ext_clock(void *const p_dev, uint32_t *ext_clock)
{
    *ext_clock = ((vl53l9_module_t *)p_dev)->cfg.ext_clock_hz;
    return VL53L9_ERROR_NONE;
}

/* ================================================================== */
/* 3. Module API                                                       */
/* ================================================================== */

static bool st_ok(int r, const char *what)
{
    if (r != VL53L9_ERROR_NONE) ESP_LOGE(TAG, "%s failed: VL53L9 error %d", what, r);
    return r == VL53L9_ERROR_NONE;
}

/* write COMMAND, wait until the FW clears it */
static int send_cmd(vl53l9_module_t *h, uint8_t cmd, uint32_t timeout_ms)
{
    int r = vl53l9_write8(h, REG_COMMAND, cmd);
    for (uint32_t t = 0; r == VL53L9_ERROR_NONE && t < timeout_ms; t++) {
        uint8_t v = 0xFF;
        r = vl53l9_read8(h, REG_COMMAND, &v);
        if (r == VL53L9_ERROR_NONE && v == 0) return VL53L9_ERROR_NONE;
        vl53l9_wait_ms(h, 1);
    }
    return (r == VL53L9_ERROR_NONE) ? VL53L9_ERROR_TIMEOUT : r;
}

bool vl53l9_module_geometry(uint8_t binning, uint16_t *w, uint16_t *h)
{
    switch (binning) {
    case 2:  *w = 54; *h = 42; return true;
    case 4:  *w = 24; *h = 24; return true;   /* possibly cropped by the sensor, see FINAL size */
    case 6:  *w = 18; *h = 14; return true;
    case 8:  *w = 12; *h = 10; return true;
    case 12: *w = 8;  *h = 8;  return true;
    case 24: *w = 4;  *h = 4;  return true;
    default: return false;
    }
}

esp_err_t vl53l9_module_create(const vl53l9_module_config_t *cfg, vl53l9_module_t **out)
{
    if (!cfg || !out || !cfg->bus || cfg->pin_xshut == GPIO_NUM_NC || cfg->pin_apclk == GPIO_NUM_NC) {
        return ESP_ERR_INVALID_ARG;
    }
    vl53l9_module_t *h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;
    h->cfg = *cfg;

    /* XSHUT: push-pull output, LOW first -> sensor in HW standby, 0x29 released */
    gpio_set_level(cfg->pin_xshut, 0);
    gpio_config_t out_cfg = {
        .pin_bit_mask = 1ULL << cfg->pin_xshut,
        .mode = GPIO_MODE_OUTPUT,
    };
    esp_err_t err = gpio_config(&out_cfg);
    gpio_set_level(cfg->pin_xshut, 0);

    /* INTR: plain input (frames are polled via FRAME_READY, as in VL53L9onESP) */
    if (err == ESP_OK && cfg->pin_intr != GPIO_NUM_NC) {
        gpio_config_t in_cfg = { .pin_bit_mask = 1ULL << cfg->pin_intr, .mode = GPIO_MODE_INPUT };
        err = gpio_config(&in_cfg);
    }

    /* SYNC_IN: not used (sensor runs autonomous) -> high impedance input */
    if (err == ESP_OK && cfg->pin_sync != GPIO_NUM_NC) {
        gpio_config_t s_cfg = { .pin_bit_mask = 1ULL << cfg->pin_sync, .mode = GPIO_MODE_INPUT };
        err = gpio_config(&s_cfg);
    }

    /* AP_CLK */
    if (err == ESP_OK) {
        if (cfg->apclk_from_esp) {
            ESP_LOGW(TAG, "Driving AP_CLK = %" PRIu32 " Hz from GPIO%d (on-board oscillator must be off, R25 fitted / R23 fitted)",
                     cfg->ext_clock_hz, cfg->pin_apclk);
            err = apclk_start_ledc(cfg);
        } else {
            gpio_config_t a = { .pin_bit_mask = 1ULL << cfg->pin_apclk, .mode = GPIO_MODE_INPUT };
            err = gpio_config(&a);
        }
    }

    /* I2C device - no bus traffic here */
    if (err == ESP_OK) {
        i2c_device_config_t dcfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address  = cfg->i2c_addr,
            .scl_speed_hz    = cfg->i2c_hz,
        };
        err = i2c_master_bus_add_device(cfg->bus, &dcfg, &h->dev);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "create failed: %s", esp_err_to_name(err));
        free(h);
        return err;
    }
    ESP_LOGI(TAG, "created: addr 0x%02x @ %" PRIu32 " Hz, XSHUT=%d (low) INTR=%d SYNC=%d AP_CLK=%d",
             cfg->i2c_addr, cfg->i2c_hz, cfg->pin_xshut, cfg->pin_intr, cfg->pin_sync, cfg->pin_apclk);
    *out = h;
    return ESP_OK;
}

void vl53l9_module_power_off(vl53l9_module_t *h)
{
    if (h) gpio_set_level(h->cfg.pin_xshut, 0);
}

void vl53l9_module_power_on(vl53l9_module_t *h)
{
    if (!h) return;
    gpio_set_level(h->cfg.pin_xshut, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(h->cfg.pin_xshut, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
}

void vl53l9_module_log_status(vl53l9_module_t *h, const char *why)
{
    vl53l9_status_t st;
    memset(&st, 0, sizeof(st));
    if (vl53l9_get_status(h, &st) == VL53L9_ERROR_NONE) {
        uint8_t err_bits = 0;
        memcpy(&err_bits, &st.error, 1);
        ESP_LOGI(TAG, "[%s] FSM=%u cmd_err=%u fw_err=0x%04x err_bits=0x%02x ldd={%02x %02x %02x %02x %02x}",
                 why, st.fsm, st.command, st.firmware, err_bits,
                 st.laser_driver[0], st.laser_driver[1], st.laser_driver[2],
                 st.laser_driver[3], st.laser_driver[4]);
    }
}

esp_err_t vl53l9_module_boot(vl53l9_module_t *h)
{
    if (!h) return ESP_ERR_INVALID_ARG;

    uint32_t id = 0;
    if (!st_ok(vl53l9_get_device_id(h, &id), "read device id")) return ESP_FAIL;
    ESP_LOGI(TAG, "DEVICE_MODEL_ID = 0x%08" PRIx32 " -> %s", id,
             id == VL53L9_MODULE_MODEL_ID ? "OK" : "UNEXPECTED");
    if (id != VL53L9_MODULE_MODEL_ID) return ESP_ERR_NOT_FOUND;

    uint8_t fsm = 0;
    vl53l9_read8(h, REG_SYSTEM_FSM, &fsm);
    ESP_LOGI(TAG, "FSM at start: %u (1=READY_TO_BOOT 2=STANDBY 3=STREAMING)", fsm);

    if (fsm == FSM_STREAMING) {                     /* survived an ESP reset */
        st_ok(vl53l9_stop(h), "stop stale stream");
        vl53l9_wait_ms(h, 20);
        vl53l9_read8(h, REG_SYSTEM_FSM, &fsm);
    }
    if (fsm == FSM_READY_TO_BOOT) {
        ESP_LOGI(TAG, "uploading FW patch (32 kB) + boot, EXT_CLOCK=%" PRIu32 " Hz ...", h->cfg.ext_clock_hz);
        uint32_t t0 = esp_log_timestamp();
        if (!st_ok(vl53l9_init(h), "vl53l9_init (patch/boot)")) {
            vl53l9_module_log_status(h, "init");
            return ESP_FAIL;
        }
        ESP_LOGI(TAG, "boot done in %" PRIu32 " ms", esp_log_timestamp() - t0);
    } else if (fsm != FSM_STANDBY) {
        ESP_LOGE(TAG, "unexpected FSM state %u", fsm);
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t pv[2] = {0};
    vl53l9_read(h, REG_PATCH_REVISION, pv, 2);
    ESP_LOGI(TAG, "FW patch %u.%u running", pv[1], pv[0]);
    vl53l9_module_log_status(h, "standby");
    return ESP_OK;
}

esp_err_t vl53l9_module_start(vl53l9_module_t *h, const vl53l9_ranging_config_t *rc)
{
    if (!h || !rc) return ESP_ERR_INVALID_ARG;
    if (!vl53l9_module_geometry(rc->binning, &h->width, &h->height)) {
        ESP_LOGE(TAG, "invalid binning %u (2,4,6,8,12,24)", rc->binning);
        return ESP_ERR_INVALID_ARG;
    }
    h->binning = rc->binning;
    h->frame_period_ms = rc->frame_period_ms;

    if (!st_ok(vl53l9_set_sync_mode(h, VL53L9_SYNC_AUTONOMOUS), "sync mode")) return ESP_FAIL;
    if (!st_ok(vl53l9_set_power_mode(h, VL53L9_POWER_REGULAR), "power mode")) return ESP_FAIL;
    if (!st_ok(vl53l9_set_frame_period(h, rc->frame_period_ms * 1000U), "frame period")) return ESP_FAIL;
    if (!st_ok(vl53l9_set_context(h, VL53L9_CONTEXT_SHORT), "context")) return ESP_FAIL;
    if (!st_ok(vl53l9_set_binning(h, VL53L9_CONTEXT_SHORT, rc->binning), "binning")) return ESP_FAIL;
    if (!st_ok(vl53l9_set_dss_mode(h, VL53L9_CONTEXT_SHORT, VL53L9_DSS_DISABLED), "dss")) return ESP_FAIL;
    if (!st_ok(vl53l9_set_exposure(h, VL53L9_CONTEXT_SHORT, rc->exposure_ms), "exposure")) return ESP_FAIL;

    /* data via control interface (I2C) instead of MIPI CSI-2, INTR pad signalling (CMOS) */
    vl53l9_hw_config_t hw;
    memset(&hw, 0, sizeof(hw));
    if (!st_ok(vl53l9_get_hw_config(h, &hw), "get hw config")) return ESP_FAIL;
    hw.output_interface   = true;
    hw.signaling_mode     = true;
    hw.interrupt_pad_mode = false;
    if (!st_ok(vl53l9_set_hw_config(h, hw), "set hw config")) return ESP_FAIL;

    ESP_LOGW(TAG, "Starting ranging: binning %u (%ux%u), %" PRIu32 " ms period, %u ms exposure (laser ON, 3V3 >= 1 A!)",
             rc->binning, h->width, h->height, rc->frame_period_ms, rc->exposure_ms);
    if (!st_ok(vl53l9_start(h), "start")) { vl53l9_module_log_status(h, "start"); return ESP_FAIL; }

    for (int i = 0; i < 500; i++) {
        uint8_t fsm = 0;
        vl53l9_read8(h, REG_SYSTEM_FSM, &fsm);
        if (fsm == FSM_STREAMING) {
            /* bursts > 4 bytes need the fast clock (UM3683); ignore if FW refuses */
            int r = send_cmd(h, CMD_FAST_CLOCK, 10);
            if (r) ESP_LOGW(TAG, "FAST_CLOCK command: %d", r);
            uint32_t wh = 0;
            vl53l9_read32(h, REG_FINAL_SIZE, &wh);
            ESP_LOGI(TAG, "STREAMING, FINAL_WIDTH=%u FINAL_HEIGHT=%u",
                     (unsigned)((wh >> 8) & 0xFF), (unsigned)((wh >> 16) & 0xFF));
            return ESP_OK;
        }
        vl53l9_wait_ms(h, 1);
    }
    vl53l9_module_log_status(h, "no STREAMING");
    return ESP_ERR_TIMEOUT;
}

esp_err_t vl53l9_module_stop(vl53l9_module_t *h)
{
    if (!h) return ESP_ERR_INVALID_ARG;
    uint8_t fsm = 0;
    vl53l9_read8(h, REG_SYSTEM_FSM, &fsm);
    if (fsm != FSM_STREAMING) return ESP_OK;
    return st_ok(vl53l9_stop(h), "stop") ? ESP_OK : ESP_FAIL;
}

esp_err_t vl53l9_module_read_frame(vl53l9_module_t *h, uint32_t timeout_ms, vl53l9_frame_t *out)
{
    if (!h || !out || h->width == 0) return ESP_ERR_INVALID_ARG;

    /* poll FRAME_READY; at least one tick between polls */
    TickType_t step = pdMS_TO_TICKS(2);
    if (step == 0) step = 1;
    TickType_t t0 = xTaskGetTickCount();
    uint8_t ready = 0;
    do {
        vTaskDelay(step);
        if (vl53l9_read8(h, REG_FRAME_READY, &ready) != VL53L9_ERROR_NONE) ready = 0;
    } while (!(ready & 1) && (xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms));
    if (!(ready & 1)) return ESP_ERR_TIMEOUT;

    const uint32_t zones = (uint32_t)h->width * h->height;
    int r1 = vl53l9_read(h, REG_STATUS_LINE, out->status_line, sizeof(out->status_line));
    int r2 = vl53l9_read(h, DISTANCE_PLANE, (uint8_t *)h->plane, zones * 2U);
    int r3 = VL53L9_ERROR_NONE;
    if (h->read_amplitude) {                           /* amplitude plane follows the distance plane */
        r3 = vl53l9_read(h, (uint16_t)(DISTANCE_PLANE + zones * 2U), (uint8_t *)h->amp, zones * 2U);
    }
    send_cmd(h, CMD_ACK_FRAME, 20);                    /* release the buffer for the next frame */
    if (r1 != VL53L9_ERROR_NONE || r2 != VL53L9_ERROR_NONE || r3 != VL53L9_ERROR_NONE) return ESP_FAIL;

    const uint8_t *s = out->status_line;
    out->frame_counter = (uint32_t)s[0] | ((uint32_t)s[1] << 8) | ((uint32_t)s[2] << 16) | ((uint32_t)s[3] << 24);
    out->temperature_c = (int16_t)(s[4] | (s[5] << 8));
    /* bit 15 (STEP4/5 long-range flag, 0 = STEPC) is kept; the host masks it */
    out->width  = h->width;
    out->height = h->height;
    out->distance_mm = h->plane;
    out->amplitude   = h->read_amplitude ? h->amp : NULL;
    return ESP_OK;
}

void vl53l9_module_set_read_amplitude(vl53l9_module_t *h, bool enable)
{
    if (h) h->read_amplitude = enable;
}

esp_err_t vl53l9_module_get_calib_data(vl53l9_module_t *h, uint8_t *buf)
{
    if (!h || !buf) return ESP_ERR_INVALID_ARG;
    uint8_t fsm = 0;
    vl53l9_read8(h, REG_SYSTEM_FSM, &fsm);
    if (fsm != FSM_STANDBY) {
        ESP_LOGE(TAG, "calibration data needs STANDBY (FSM %u)", fsm);
        return ESP_ERR_INVALID_STATE;
    }
    /* ST core switches to the fast clock, reads VL53L9_CALIB_DATA_SIZE bytes at 0x05CC, back to ext clock */
    return st_ok(vl53l9_get_calib_data(h, buf), "get calib data") ? ESP_OK : ESP_FAIL;
}
