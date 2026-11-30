/*
 * VL53L9onESP – STEVAL-VL53L9 (VL53L9CX) on ESP32-S3, depth frames over I2C.
 *
 *   1. HAL: GPIO, I2C, AP_CLK (LEDC or on-board oscillator), EEPROM bus check
 *   2. XSHUT reset with clock running, read model ID
 *   3. ST core driver: vl53l9_init() = EXT_CLOCK, supplies, FW patch upload, BOOT, defaults
 *   4. Ranging profile (binning, exposure, period), OUTPUT_IF = control interface
 *   5. Loop: FRAME_READY -> read status line + distance plane -> ACK -> print "#F,..." line
 *
 * Frame layout while streaming (UM3683 + reference processing code):
 *   0x0028 : 100-byte status line (frame counter, temperature, error code, ...)
 *   0x1800 : distance plane, raw_w*raw_h u16 LE, bits 14..0 = raw distance (~mm,
 *            before ST's per-zone calibration), bit 15 = main-range flag
 *   then amplitude and ambient planes of the same size.
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "steval_hal.h"
#include "vl53l9_regs.h"
#include "vl53l9.h"               /* ST core driver */
#include "vl53l9_platform.h"      /* ST platform prototypes (implemented in st_platform_glue.c) */

void st_glue_set_ext_clock(uint32_t hz);

static const char *TAG = "vl53l9";

#define STATUS_LINE_ADDR   0x0028
#define STATUS_LINE_BYTES  100
#define DISTANCE_PLANE     0x1800
#define FRAME_READY_ADDR   0x008E
#define CMD_ACK_FRAME      6
#define CMD_FAST_CLOCK     7

#define MAX_ZONES (54 * 42)
static uint16_t s_raw[MAX_ZONES];
static uint16_t s_zones[MAX_ZONES];
static char     s_line[32 + MAX_ZONES * 4 + 2];
static vl53l9_platform_t s_dev;   /* p_dev for the ST driver */

/* binning -> raw plane size (ST geometry table) */
static bool geometry(uint8_t binning, int *w, int *h)
{
    switch (binning) {
    case 2:  *w = 54; *h = 42; return true;
    case 4:  *w = 24; *h = 24; return true;   /* cropped to 24x20 by the sensor? read FINAL_W/H */
    case 6:  *w = 18; *h = 14; return true;
    case 8:  *w = 12; *h = 10; return true;
    case 12: *w = 8;  *h = 8;  return true;
    case 24: *w = 4;  *h = 4;  return true;
    default: return false;
    }
}

static bool ok(int r, const char *what)
{
    if (r != VL53L9_ERROR_NONE) ESP_LOGE(TAG, "%s failed: VL53L9 error %d", what, r);
    return r == VL53L9_ERROR_NONE;
}

static void print_status(const char *why)
{
    vl53l9_status_t st = {0};
    if (vl53l9_get_status(&s_dev, &st) == VL53L9_ERROR_NONE) {
        ESP_LOGI(TAG, "[%s] FSM=%u cmd_err=%u fw_err=0x%04x err_bits=0x%02x ldd={%02x %02x %02x %02x %02x}",
                 why, st.fsm, st.command, st.firmware, *(uint8_t *)&st.error,
                 st.laser_driver[0], st.laser_driver[1], st.laser_driver[2],
                 st.laser_driver[3], st.laser_driver[4]);
    }
}

static void emit_frame(uint32_t frame, int w, int h, int temp_c, const uint16_t *z)
{
    static const char hx[] = "0123456789abcdef";
    int n = snprintf(s_line, 32, "#F,%" PRIu32 ",%d,%d,%d,", frame, w, h, temp_c);
    char *o = s_line + n;
    for (int i = 0; i < w * h; i++) {
        uint16_t v = z[i];
        *o++ = hx[(v >> 12) & 0xF]; *o++ = hx[(v >> 8) & 0xF];
        *o++ = hx[(v >> 4) & 0xF];  *o++ = hx[v & 0xF];
    }
    *o++ = '\n';
    fwrite(s_line, 1, o - s_line, stdout);
    fflush(stdout);
}

/* write COMMAND, wait until FW clears it */
static int send_cmd(uint8_t cmd, uint32_t timeout_ms)
{
    int r = vl53l9_write8(&s_dev, VL53L9_REG_COMMAND, cmd);
    for (uint32_t t = 0; r == VL53L9_ERROR_NONE && t < timeout_ms; t++) {
        uint8_t v = 0xFF;
        r = vl53l9_read8(&s_dev, VL53L9_REG_COMMAND, &v);
        if (v == 0) return r;
        vl53l9_wait_ms(&s_dev, 1);
    }
    return (r == VL53L9_ERROR_NONE) ? VL53L9_ERROR_TIMEOUT : r;
}

static bool __attribute__((unused)) bring_up(uint32_t ext_clk)
{
    uint32_t id = 0;
    if (!ok(vl53l9_get_device_id(&s_dev, &id), "read device id")) return false;
    ESP_LOGI(TAG, "DEVICE_MODEL_ID = 0x%08" PRIx32 " -> %s", id,
             id == VL53L9_MODEL_ID_VALUE ? "OK" : "UNEXPECTED");
    if (id != VL53L9_MODEL_ID_VALUE) return false;

    uint8_t fsm = 0;
    vl53l9_read8(&s_dev, VL53L9_REG_SYSTEM_FSM, &fsm);
    ESP_LOGI(TAG, "FSM at start: %u (1=READY_TO_BOOT 2=STANDBY 3=STREAMING)", fsm);

    if (fsm == VL53L9_FSM_STREAMING) {           /* survived an ESP reset */
        ok(vl53l9_stop(&s_dev), "stop stale stream");
        vl53l9_wait_ms(&s_dev, 20);
        vl53l9_read8(&s_dev, VL53L9_REG_SYSTEM_FSM, &fsm);
    }
    if (fsm == VL53L9_FSM_READY_TO_BOOT) {
        ESP_LOGI(TAG, "vl53l9_init: uploading FW patch (32 kB) + boot, EXT_CLOCK=%" PRIu32 " Hz ...", ext_clk);
        int64_t t0 = esp_log_timestamp();
        if (!ok(vl53l9_init(&s_dev), "vl53l9_init (patch/boot)")) {
            print_status("init");
            return false;
        }
        ESP_LOGI(TAG, "boot done in %" PRIu32 " ms", (uint32_t)(esp_log_timestamp() - t0));
    } else if (fsm != VL53L9_FSM_STANDBY) {
        ESP_LOGE(TAG, "unexpected FSM state %u", fsm);
        return false;
    }

    uint8_t pv[2] = {0};
    vl53l9_read(&s_dev, VL53L9_REG_PATCH_REVISION, pv, 2);
    ESP_LOGI(TAG, "FW patch %u.%u running", pv[1], pv[0]);
    print_status("standby");
    return true;
}

static bool __attribute__((unused)) configure_and_start(uint8_t binning)
{
    if (!ok(vl53l9_set_sync_mode(&s_dev, VL53L9_SYNC_AUTONOMOUS), "sync mode")) return false;
    if (!ok(vl53l9_set_power_mode(&s_dev, VL53L9_POWER_REGULAR), "power mode")) return false;
    if (!ok(vl53l9_set_frame_period(&s_dev, CONFIG_VL53L9_FRAME_PERIOD_MS * 1000U), "frame period")) return false;
    if (!ok(vl53l9_set_context(&s_dev, VL53L9_CONTEXT_SHORT), "context")) return false;
    if (!ok(vl53l9_set_binning(&s_dev, VL53L9_CONTEXT_SHORT, binning), "binning")) return false;
    if (!ok(vl53l9_set_dss_mode(&s_dev, VL53L9_CONTEXT_SHORT, VL53L9_DSS_DISABLED), "dss")) return false;
    if (!ok(vl53l9_set_exposure(&s_dev, VL53L9_CONTEXT_SHORT, CONFIG_VL53L9_EXPOSURE_MS), "exposure")) return false;

    /* data via control interface (I3C/I2C) instead of MIPI CSI-2, INTR pad signalling */
    vl53l9_hw_config_t hw = {0};
    if (!ok(vl53l9_get_hw_config(&s_dev, &hw), "get hw config")) return false;
    hw.output_interface = true;        /* VL53L9_OUTPUT_I3C */
    hw.signaling_mode = true;          /* interrupt pad */
    hw.interrupt_pad_mode = false;     /* CMOS */
    if (!ok(vl53l9_set_hw_config(&s_dev, hw), "set hw config")) return false;

    ESP_LOGW(TAG, "Starting ranging: binning %u, %d ms period, %d ms exposure (laser ON, 3V3 >= 1 A!)",
             binning, CONFIG_VL53L9_FRAME_PERIOD_MS, CONFIG_VL53L9_EXPOSURE_MS);
    if (!ok(vl53l9_start(&s_dev), "start")) { print_status("start"); return false; }
    for (int i = 0; i < 500; i++) {
        uint8_t fsm = 0;
        vl53l9_read8(&s_dev, VL53L9_REG_SYSTEM_FSM, &fsm);
        if (fsm == VL53L9_FSM_STREAMING) {
            /* bursts > 4 bytes need the fast clock (UM3683); ignore if FW refuses */
            int r = send_cmd(CMD_FAST_CLOCK, 10);
            if (r) ESP_LOGW(TAG, "FAST_CLOCK command: %d", r);
            uint32_t wh = 0;
            vl53l9_read32(&s_dev, 0x0090, &wh);
            ESP_LOGI(TAG, "STREAMING, FINAL_WIDTH=%u FINAL_HEIGHT=%u",
                     (unsigned)((wh >> 8) & 0xFF), (unsigned)((wh >> 16) & 0xFF));
            return true;
        }
        vl53l9_wait_ms(&s_dev, 1);
    }
    print_status("no STREAMING");
    return false;
}

static void __attribute__((unused)) frame_loop(uint8_t binning)
{
    int w, h;
    geometry(binning, &w, &h);
    uint8_t status[STATUS_LINE_BYTES];
    uint32_t timeout_ms = 2U * CONFIG_VL53L9_FRAME_PERIOD_MS + 200U;
    uint32_t misses = 0;
    int64_t acc_wait = 0, acc_read = 0, acc_ack = 0, acc_emit = 0;
    int nacc = 0;

    for (;;) {
        int64_t t0 = esp_timer_get_time();
        uint8_t ready = 0;
        uint32_t t = 0;
        do {
            vl53l9_wait_ms(&s_dev, 2);
            t += 2;
            vl53l9_read8(&s_dev, FRAME_READY_ADDR, &ready);
        } while (!(ready & 1) && t < timeout_ms);

        if (!(ready & 1)) {
            ESP_LOGW(TAG, "no FRAME_READY within %" PRIu32 " ms", timeout_ms);
            print_status("timeout");
            if (++misses >= 5) {
                ESP_LOGE(TAG, "giving up: check 3V3 supply (laser peaks) and status above");
                return;
            }
            continue;
        }
        misses = 0;
        int64_t t1 = esp_timer_get_time();

        int r1 = vl53l9_read(&s_dev, STATUS_LINE_ADDR, status, sizeof(status));
        int r2 = vl53l9_read(&s_dev, DISTANCE_PLANE, (uint8_t *)s_raw, (uint32_t)w * h * 2U);
        int64_t t2 = esp_timer_get_time();
        send_cmd(CMD_ACK_FRAME, 20);                 /* release the buffer for the next frame */
        int64_t t3 = esp_timer_get_time();
        if (r1 || r2) continue;

        uint32_t fc = status[0] | (status[1] << 8) | (status[2] << 16) | ((uint32_t)status[3] << 24);
        int temp = (int16_t)(status[4] | (status[5] << 8));
        for (int i = 0; i < w * h; i++) {
            s_zones[i] = s_raw[i] & 0x7FFF;          /* drop main-range flag, raw (uncalibrated) mm */
        }
        emit_frame(fc, w, h, temp, s_zones);
        int64_t t4 = esp_timer_get_time();
        acc_wait += t1 - t0; acc_read += t2 - t1; acc_ack += t3 - t2; acc_emit += t4 - t3;
        if (++nacc == 10) {
            ESP_LOGI(TAG, "timing/frame [ms]: wait %.1f  i2c read %.1f  ack %.1f  emit %.1f",
                     acc_wait / 1e4, acc_read / 1e4, acc_ack / 1e4, acc_emit / 1e4);
            acc_wait = acc_read = acc_ack = acc_emit = 0;
            nacc = 0;
        }
    }
}

static void __attribute__((unused)) frame_loop_test_pattern(void)
{
    const int w = 54, h = 42;
    ESP_LOGW(TAG, "TEST PATTERN mode (laser off) – disable VL53L9_TEST_PATTERN for real data");
    for (uint32_t f = 0;; f++) {
        int cx = (int)(f * 3) % w, cy = h / 2;
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) {
                int d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                int mm = 400 + d2 * 2 + y * 20;
                s_zones[y * w + x] = (uint16_t)(mm > 4000 ? 4000 : mm);
            }
        s_zones[0] = 0;
        emit_frame(f, w, h, 0, s_zones);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(vl53l9_platform_init(&s_dev));

    uint8_t ee[16] = {0};
    esp_err_t e = steval_eeprom_read(&s_dev, 0x0000, ee, sizeof(ee));
    if (e == ESP_OK) {
        ESP_LOG_BUFFER_HEXDUMP("eeprom@0x55", ee, sizeof(ee), ESP_LOG_INFO);
    } else {
        ESP_LOGE(TAG, "EEPROM @0x55 not answering (%s): wiring / JP3 / power", esp_err_to_name(e));
    }

#if CONFIG_VL53L9_APCLK_FROM_ESP
    const uint32_t ext_clk = CONFIG_VL53L9_APCLK_HZ;
#else
    const uint32_t ext_clk = 12000000;           /* on-board oscillator Y1 */
#endif
    st_glue_set_ext_clock(ext_clk);

    /* clean reset with the clock already running */
    vl53l9_set_xshut(&s_dev, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    vl53l9_set_xshut(&s_dev, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

#if CONFIG_VL53L9_TEST_PATTERN
    frame_loop_test_pattern();
#else
    const uint8_t binning = CONFIG_VL53L9_BINNING;
    int w, h;
    if (!geometry(binning, &w, &h)) {
        ESP_LOGE(TAG, "invalid binning %u (2,4,6,8,12,24)", binning);
        for (;;) vTaskDelay(portMAX_DELAY);
    }
    /* Retry forever: a laser-driver fault needs a full sensor reboot (UM3683),
     * so every attempt starts with an XSHUT reset + patch upload. */
    for (int attempt = 1;; attempt++) {
        ESP_LOGI(TAG, "=== attempt %d ===", attempt);
        if (attempt > 1) {
            vl53l9_set_xshut(&s_dev, 0);
            vTaskDelay(pdMS_TO_TICKS(10));
            vl53l9_set_xshut(&s_dev, 1);
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (bring_up(ext_clk) && configure_and_start(binning)) {
            frame_loop(binning);
            uint8_t fsm = 0;
            vl53l9_read8(&s_dev, VL53L9_REG_SYSTEM_FSM, &fsm);
            if (fsm == VL53L9_FSM_STREAMING) ok(vl53l9_stop(&s_dev), "stop");
        }
        print_status("failed, retry in 3 s");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
#endif
}
