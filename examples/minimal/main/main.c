/*
 * Minimal VL53L9CX (STEVAL-VL53L9) example for ESP32-S3.
 *
 *   1. I2C scan with XSHUT low and XSHUT high   -> who answers on the bus?
 *   2. AP_CLK frequency with XSHUT low / high   -> is the sensor clock running?
 *   3. Poll DEVICE_MODEL_ID (expect "S3L9")      -> sensor alive
 *   4. EXT_CLOCK = 12 MHz, BOOT, READ_TEMPERATURE -> sensor firmware works
 *
 * Wiring (J2): SDA=GPIO4 SCL=GPIO5 AP_CLK=GPIO16 XSHUT=GPIO6 INTR=GPIO7, JP3 = 3V3.
 * I2C: 7-bit 0x29, 16-bit big-endian index, 32-bit little-endian data, STOP between write & read.
 */
#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/pulse_cnt.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#define PIN_SDA    4
#define PIN_SCL    5
#define PIN_XSHUT  6
#define PIN_INTR   7
#define PIN_APCLK  16
#define I2C_HZ     100000
#define ADDR       0x29

static const char *TAG = "min";
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;

/* ---------- register access ---------- */
static esp_err_t rd32(uint16_t reg, uint32_t *v)
{
    uint8_t idx[2] = { reg >> 8, reg & 0xFF }, b[4];
    esp_err_t e = i2c_master_transmit(dev, idx, 2, 50);
    if (e == ESP_OK) e = i2c_master_receive(dev, b, 4, 50);
    if (e == ESP_OK) *v = b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24);
    return e;
}

static esp_err_t wr(uint16_t reg, const uint8_t *d, int n)
{
    uint8_t buf[6] = { reg >> 8, reg & 0xFF };
    for (int i = 0; i < n; i++) buf[2 + i] = d[i];
    return i2c_master_transmit(dev, buf, 2 + n, 50);
}

static esp_err_t command(uint8_t cmd, int timeout_ms)
{
    esp_err_t e = wr(0x0400, &cmd, 1);
    uint32_t v = 0xFF;
    for (int t = 0; e == ESP_OK && t < timeout_ms; t++) {
        vTaskDelay(pdMS_TO_TICKS(1));
        if ((e = rd32(0x0400, &v)) == ESP_OK && (v & 0xFF) == 0) return ESP_OK;
    }
    return e == ESP_OK ? ESP_ERR_TIMEOUT : e;
}

/* ---------- diagnostics ---------- */
static void scan(const char *when)
{
    char line[160]; int n = 0;
    for (uint8_t a = 0x08; a < 0x78; a++)
        if (i2c_master_probe(bus, a, 20) == ESP_OK) n += snprintf(line + n, sizeof(line) - n, " 0x%02x", a);
    ESP_LOGI(TAG, "I2C scan (%s):%s", when, n ? line : " nothing");
}

static uint32_t apclk_hz(void)
{
    pcnt_unit_handle_t u; pcnt_channel_handle_t c; int cnt = 0;
    pcnt_unit_config_t uc = { .low_limit = -1, .high_limit = 32767 };
    pcnt_chan_config_t cc = { .edge_gpio_num = PIN_APCLK, .level_gpio_num = -1 };
    pcnt_new_unit(&uc, &u);
    pcnt_new_channel(u, &cc, &c);
    pcnt_channel_set_edge_action(c, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
    pcnt_unit_enable(u); pcnt_unit_clear_count(u); pcnt_unit_start(u);
    esp_rom_delay_us(2000);
    pcnt_unit_stop(u); pcnt_unit_get_count(u, &cnt); pcnt_unit_disable(u);
    pcnt_del_channel(c); pcnt_del_unit(u);
    return cnt * 500u;
}

void app_main(void)
{
    gpio_config_t o = { .pin_bit_mask = 1ULL << PIN_XSHUT, .mode = GPIO_MODE_INPUT_OUTPUT };
    gpio_config(&o);
    gpio_set_level(PIN_XSHUT, 0);
    gpio_config_t i = { .pin_bit_mask = (1ULL << PIN_INTR) | (1ULL << PIN_APCLK), .mode = GPIO_MODE_INPUT };
    gpio_config(&i);

    i2c_master_bus_config_t bc = { .i2c_port = 0, .sda_io_num = PIN_SDA, .scl_io_num = PIN_SCL,
                                   .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7 };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
    i2c_device_config_t dc = { .device_address = ADDR, .scl_speed_hz = I2C_HZ };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dc, &dev));

    ESP_LOGI(TAG, "idle levels: SDA=%d SCL=%d INTR=%d", gpio_get_level(PIN_SDA), gpio_get_level(PIN_SCL),
             gpio_get_level(PIN_INTR));

    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "XSHUT=0: AP_CLK ~%" PRIu32 " Hz", apclk_hz());
    scan("XSHUT=0");

    gpio_set_level(PIN_XSHUT, 1);
    ESP_LOGI(TAG, "XSHUT pin readback=%d", gpio_get_level(PIN_XSHUT));
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "XSHUT=1: AP_CLK ~%" PRIu32 " Hz", apclk_hz());
    scan("XSHUT=1");

    /* Poll the ID for up to 1 s after XSHUT release */
    uint32_t id = 0; esp_err_t e = ESP_FAIL; int t;
    for (t = 0; t < 1000 && (e = rd32(0x0000, &id)) != ESP_OK; t += 10) vTaskDelay(pdMS_TO_TICKS(10));
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "VL53L9CX @0x29 never ACKed (%s)", esp_err_to_name(e));
        goto idle;
    }
    ESP_LOGI(TAG, "MODEL_ID=0x%08" PRIx32 " \"%c%c%c%c\" after ~%d ms -> %s", id, (char)(id >> 24),
             (char)(id >> 16), (char)(id >> 8), (char)id, t + 50, id == 0x53334C39 ? "OK" : "??");

    uint32_t fsm = 0;
    rd32(0x008C, &fsm);
    ESP_LOGI(TAG, "SYSTEM_FSM=%" PRIu32 " (1=READY_TO_BOOT)", fsm & 0xFF);

    uint8_t clk[4] = { 0x00, 0x1B, 0xB7, 0x00 };   /* 12 000 000 Hz, LE */
    wr(0x042C, clk, 4);
    e = command(1 /*BOOT*/, 2000);
    rd32(0x008C, &fsm);
    ESP_LOGI(TAG, "BOOT: %s  FSM=%" PRIu32 " (2=STANDBY) CMD_ERR=0x%02" PRIx32, esp_err_to_name(e),
             fsm & 0xFF, (fsm >> 8) & 0xFF);

    for (;;) {
        uint32_t temp = 0;
        if (command(4 /*READ_TEMPERATURE*/, 200) == ESP_OK && rd32(0x002C, &temp) == ESP_OK)
            ESP_LOGI(TAG, "die temperature: %d degC", (int16_t)(temp & 0xFFFF));
        else
            ESP_LOGW(TAG, "temperature read failed");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
idle:
    for (;;) vTaskDelay(portMAX_DELAY);
}
