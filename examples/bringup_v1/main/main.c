/*
 * VL53L9onESP – minimal bring-up of the STEVAL-VL53L9 (VL53L9CX) on an ESP32-S3.
 *
 * Steps:
 *   1. GPIO / I2C / (optional) AP_CLK setup
 *   2. I2C sanity check via on-board EEPROM (0x55) – works even with XSHUT low
 *   3. Check AP_CLK frequency from the on-board 12 MHz oscillator
 *   4. XSHUT high -> read DEVICE_MODEL_ID (expect 0x53334C39 "S3L9") + revisions
 *   5. Write EXT_CLOCK, (optional) BOOT command -> STANDBY, read temperature
 *   6. (optional, experimental) start streaming, poll FRAME_READY, ACK frames
 *
 * Full depth-map readout needs ST's core driver + FW patch (X-CUBE-53L9A1),
 * which can be ported on top of vl53l9_platform.c.
 */
#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "vl53l9_platform.h"
#include "vl53l9_regs.h"

static const char *TAG = "vl53l9";

static const char *fsm_name(uint8_t s)
{
    switch (s) {
    case VL53L9_FSM_READY_TO_BOOT: return "READY_TO_BOOT";
    case VL53L9_FSM_STANDBY:       return "STANDBY";
    case VL53L9_FSM_STREAMING:     return "STREAMING";
    default:                       return "?";
    }
}

static void print_status(vl53l9_platform_t *p)
{
    uint32_t w = 0, err = 0;
    /* 0x008C: [7:0]SYSTEM_FSM [15:8]COMMAND_ERROR [23:16]FRAME_READY */
    vl53l9_rd_u32(p, VL53L9_REG_SYSTEM_FSM, &w);
    /* 0x0064: [15:0]ERROR_CODE [23:16]ERROR_STATUS */
    vl53l9_rd_u32(p, VL53L9_REG_ERROR_CODE, &err);
    ESP_LOGI(TAG, "FSM=0x%02x (%s) CMD_ERR=0x%02x FRAME_READY=%d ERROR_CODE=0x%04x ERROR_STATUS=0x%02x",
             (unsigned)(w & 0xFF), fsm_name(w & 0xFF), (unsigned)((w >> 8) & 0xFF),
             (int)((w >> 16) & 1), (unsigned)(err & 0xFFFF), (unsigned)((err >> 16) & 0xFF));
}

static bool read_identity(vl53l9_platform_t *p)
{
    uint32_t id = 0, rev = 0, ui_rom = 0, patch = 0;
    esp_err_t e = vl53l9_rd_u32(p, VL53L9_REG_DEVICE_MODEL_ID, &id);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "No ACK from VL53L9CX @0x29 (%s). Check XSHUT, 3V3, JP3, AP_CLK.", esp_err_to_name(e));
        return false;
    }
    ESP_LOGI(TAG, "DEVICE_MODEL_ID = 0x%08" PRIx32 " (%c%c%c%c) -> %s", id,
             (char)(id >> 24), (char)(id >> 16), (char)(id >> 8), (char)id,
             id == VL53L9_MODEL_ID_VALUE ? "OK" : "UNEXPECTED");

    vl53l9_rd_u32(p, VL53L9_REG_DEVICE_REVISION, &rev);
    vl53l9_rd_u32(p, VL53L9_REG_UI_REVISION, &ui_rom);   /* low half UI, high half ROM */
    vl53l9_rd_u32(p, VL53L9_REG_PATCH_REVISION, &patch);
    ESP_LOGI(TAG, "DEVICE_REVISION=0x%08" PRIx32 "  UI=%d.%d  ROM=%d.%d  PATCH=%d.%d", rev,
             (int)((ui_rom >> 8) & 0xFF), (int)(ui_rom & 0xFF),
             (int)((ui_rom >> 24) & 0xFF), (int)((ui_rom >> 16) & 0xFF),
             (int)((patch >> 8) & 0xFF), (int)(patch & 0xFF));
    return id == VL53L9_MODEL_ID_VALUE;
}

static void __attribute__((unused)) read_temperature(vl53l9_platform_t *p)
{
    uint8_t cerr = 0;
    uint32_t w = 0;
    if (vl53l9_command(p, VL53L9_CMD_READ_TEMPERATURE, 100, &cerr) == ESP_OK &&
        vl53l9_rd_u32(p, VL53L9_REG_TEMPERATURE, &w) == ESP_OK) {
        ESP_LOGI(TAG, "Temperature: %d degC (cmd_err=0x%02x)", (int)(int16_t)(w & 0xFFFF), cerr);
    } else {
        ESP_LOGW(TAG, "Temperature read failed (cmd_err=0x%02x)", cerr);
    }
}

#if CONFIG_VL53L9_TRY_STREAMING
static void stream_test(vl53l9_platform_t *p)
{
    uint8_t cerr;
    ESP_LOGW(TAG, "Experimental: starting streaming (laser ON, ~250 mA peaks on 3V3!)");
    vl53l9_wr_u8 (p, VL53L9_REG_OUTPUT_IF, 1);          /* data via control interface */
    vl53l9_wr_u8 (p, VL53L9_REG_SYNCHRO, 2);            /* autonomous */
    vl53l9_wr_u32(p, VL53L9_REG_FRAME_PERIOD, 100000);  /* 10 fps */

    if (vl53l9_command(p, VL53L9_CMD_START_STREAMING, 500, &cerr) != ESP_OK || cerr) {
        ESP_LOGE(TAG, "START_STREAMING failed, cmd_err=0x%02x", cerr);
        print_status(p);
        return;
    }

    for (int n = 0; n < 50; n++) {
        uint32_t w = 0;
        int waited = 0;
        do {
            vTaskDelay(pdMS_TO_TICKS(5));
            vl53l9_rd_u32(p, VL53L9_REG_SYSTEM_FSM, &w);
            waited += 5;
        } while (!((w >> 16) & 1) && waited < 1000);

        if (!((w >> 16) & 1)) {
            ESP_LOGW(TAG, "No FRAME_READY within 1 s");
            print_status(p);
            break;
        }
        uint32_t fc = 0, t = 0, wh = 0;
        vl53l9_rd_u32(p, VL53L9_REG_FRAME_COUNTER, &fc);
        vl53l9_rd_u32(p, VL53L9_REG_TEMPERATURE, &t);
        vl53l9_rd_u32(p, 0x0090, &wh);                    /* [15:8]FINAL_WIDTH [23:16]FINAL_HEIGHT */
        /* --> here the depth map would be read (needs CMD_FAST_CLOCK before bursts) */
        vl53l9_command(p, VL53L9_CMD_ACK_FRAME, 100, NULL);
        ESP_LOGI(TAG, "frame %" PRIu32 "  %dx%d  T=%d degC  INTR edges=%" PRIu32,
                 fc, (int)((wh >> 8) & 0xFF), (int)((wh >> 16) & 0xFF),
                 (int)(int16_t)(t & 0xFFFF), vl53l9_intr_count());
    }
    vl53l9_command(p, VL53L9_CMD_STOP_STREAMING, 500, &cerr);
    print_status(p);
}
#endif

#if CONFIG_VL53L9_FRAME_OUTPUT
/* ------------------------------------------------------------------ */
/* 1 Hz frame output for tools/view_frames.py                          */
/* Line format: #F,<frame>,<w>,<h>,<temp_c>,<w*h * 4 hex digits>\n     */
/* ------------------------------------------------------------------ */
#define MAX_ZONES  (64 * 64)
static uint16_t s_zones[MAX_ZONES];
static char     s_line[32 + MAX_ZONES * 4 + 2];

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
    fwrite(s_line, 1, o - s_line, stdout);   /* one write -> not interleaved with ESP_LOG */
    fflush(stdout);
}

static int read_temp(vl53l9_platform_t *p)
{
    uint32_t t = 0;
    vl53l9_rd_u32(p, VL53L9_REG_TEMPERATURE, &t);
    return (int16_t)(t & 0xFFFF);
}

/* Laser OFF: moving synthetic pattern so the serial link + viewer can be tested */
static void frame_loop_test_pattern(vl53l9_platform_t *p)
{
    const int w = CONFIG_VL53L9_FRAME_W, h = CONFIG_VL53L9_FRAME_H;
    ESP_LOGW(TAG, "VL53L9_DEPTH_REG = 0 -> sending TEST PATTERN %dx%d @ 1 Hz (laser off)", w, h);
    for (uint32_t f = 0;; f++) {
        uint8_t cerr;
        vl53l9_command(p, VL53L9_CMD_READ_TEMPERATURE, 100, &cerr);
        int cx = (int)(f * 3) % w, cy = h / 2;
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                uint16_t mm = (uint16_t)(400 + d2 * 2 + y * 20);   /* "ball" in front of a slanted wall */
                if (mm > 4000) mm = 4000;
                s_zones[y * w + x] = mm;                           /* plain mm, 0 = invalid */
            }
        }
        s_zones[0] = 0;                                            /* one invalid zone for testing */
        emit_frame(f, w, h, read_temp(p), s_zones);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* Laser ON: autonomous ranging at 1 fps, depth read from CONFIG_VL53L9_DEPTH_REG */
static void frame_loop_sensor(vl53l9_platform_t *p)
{
    uint8_t cerr = 0;
    ESP_LOGW(TAG, "Streaming 1 fps, depth @0x%04x (laser ON, needs 3V3 >= 1 A!)", CONFIG_VL53L9_DEPTH_REG);
    vl53l9_wr_u8 (p, VL53L9_REG_OUTPUT_IF, 1);            /* data via control interface */
    vl53l9_wr_u8 (p, VL53L9_REG_SYNCHRO, 2);              /* autonomous */
    vl53l9_wr_u32(p, VL53L9_REG_FRAME_PERIOD, 1000000);   /* 1 s (max) */

    if (vl53l9_command(p, VL53L9_CMD_START_STREAMING, 500, &cerr) != ESP_OK || cerr) {
        ESP_LOGE(TAG, "START_STREAMING failed, cmd_err=0x%02x", cerr);
        print_status(p);
        return;
    }
    /* bursts > 4 bytes need the fast I2C-side clock (see vl53l9_regs.h) */
    vl53l9_command(p, VL53L9_CMD_FAST_CLOCK, 100, &cerr);
    if (cerr) ESP_LOGW(TAG, "FAST_CLOCK cmd_err=0x%02x", cerr);

    for (;;) {
        uint32_t w32 = 0;
        int waited = 0;
        do {
            vTaskDelay(pdMS_TO_TICKS(10));
            vl53l9_rd_u32(p, VL53L9_REG_SYSTEM_FSM, &w32);
            waited += 10;
        } while (!((w32 >> 16) & 1) && waited < 2000);
        if (!((w32 >> 16) & 1)) {
            ESP_LOGW(TAG, "No FRAME_READY within 2 s");
            print_status(p);
            continue;
        }

        uint32_t fc = 0, wh = 0;
        vl53l9_rd_u32(p, VL53L9_REG_FRAME_COUNTER, &fc);
        vl53l9_rd_u32(p, 0x0090, &wh);                    /* [15:8]FINAL_WIDTH [23:16]FINAL_HEIGHT */
        int w = (wh >> 8) & 0xFF, h = (wh >> 16) & 0xFF;
        if (!w || !h) { w = CONFIG_VL53L9_FRAME_W; h = CONFIG_VL53L9_FRAME_H; }
        if (w * h > MAX_ZONES) { ESP_LOGE(TAG, "frame %dx%d too large", w, h); break; }

        /* sensor data is little endian on the wire; the ESP32-S3 is little endian too */
        size_t len = (size_t)w * h * 2;
        len = (len + 3) & ~(size_t)3;                     /* word-aligned access only */
        esp_err_t e = vl53l9_rd_multi(p, CONFIG_VL53L9_DEPTH_REG, (uint8_t *)s_zones, len);
        int temp = read_temp(p);
        vl53l9_command(p, VL53L9_CMD_ACK_FRAME, 100, NULL);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "depth read failed: %s", esp_err_to_name(e));
            continue;
        }
        emit_frame(fc, w, h, temp, s_zones);
    }
    vl53l9_command(p, VL53L9_CMD_STOP_STREAMING, 500, &cerr);
    print_status(p);
}
#endif

void app_main(void)
{
    static vl53l9_platform_t dev;
    ESP_ERROR_CHECK(vl53l9_platform_init(&dev));

    /* 1) Bus sanity check: EEPROM is powered from P1V8, independent of XSHUT */
    uint8_t ee[16] = {0};
    esp_err_t e = steval_eeprom_read(&dev, 0x0000, ee, sizeof(ee));
    if (e == ESP_OK) {
        ESP_LOG_BUFFER_HEXDUMP("eeprom@0x55", ee, sizeof(ee), ESP_LOG_INFO);
    } else {
        ESP_LOGE(TAG, "EEPROM @0x55 not answering (%s): wiring SDA/SCL/GND/3V3 or JP3 wrong",
                 esp_err_to_name(e));
    }

    /* 2) AP_CLK check */
#if !CONFIG_VL53L9_APCLK_FROM_ESP
    uint32_t hz = vl53l9_measure_apclk_hz(&dev);
    ESP_LOGI(TAG, "AP_CLK measured on GPIO%d: ~%" PRIu32 " Hz (expect ~12 MHz)", dev.pin_apclk, hz);
    if (hz < 6000000) {
        ESP_LOGW(TAG, "AP_CLK missing/low – is the AP_CLK wire connected (only for this check)?");
    }
    const uint32_t ext_clk = 12000000;
#else
    const uint32_t ext_clk = CONFIG_VL53L9_APCLK_HZ;
#endif

    /* 3) Release XSHUT */
    vl53l9_set_xshut(&dev, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    vl53l9_set_xshut(&dev, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!read_identity(&dev)) {
        ESP_LOGE(TAG, "Bring-up stopped.");
        goto idle;
    }
    print_status(&dev);

    /* 4) Boot configuration: clock frequency; AVDD=2.8 V / IOVDD=1.8 V are the defaults on the STEVAL */
    ESP_ERROR_CHECK_WITHOUT_ABORT(vl53l9_wr_u32(&dev, VL53L9_REG_EXT_CLOCK, ext_clk));
    uint32_t rb = 0;
    vl53l9_rd_u32(&dev, VL53L9_REG_EXT_CLOCK, &rb);
    ESP_LOGI(TAG, "EXT_CLOCK = %" PRIu32 " Hz", rb);

#if CONFIG_VL53L9_TRY_BOOT
    /* Boot from ROM without patch (INSTALL_PATCH = 0). ST's driver normally loads a
     * FW patch to 0x1800 first; without it ROM firmware may or may not be sufficient. */
    uint8_t cerr = 0;
    e = vl53l9_command(&dev, VL53L9_CMD_BOOT, 2000, &cerr);
    ESP_LOGI(TAG, "BOOT -> %s, cmd_err=0x%02x", esp_err_to_name(e), cerr);
    print_status(&dev);
    read_temperature(&dev);
#if CONFIG_VL53L9_TRY_STREAMING
    stream_test(&dev);
#endif
#if CONFIG_VL53L9_FRAME_OUTPUT
    if (CONFIG_VL53L9_DEPTH_REG == 0) {
        frame_loop_test_pattern(&dev);
    } else {
        frame_loop_sensor(&dev);
    }
#endif
#endif

idle:
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        ESP_LOGI(TAG, "alive, INTR edges=%" PRIu32 ", INTR level=%d", vl53l9_intr_count(),
                 gpio_get_level(dev.pin_intr));
    }
}
