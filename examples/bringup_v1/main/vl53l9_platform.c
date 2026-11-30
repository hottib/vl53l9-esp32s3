#include <string.h>
#include "vl53l9_platform.h"
#include "vl53l9_regs.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

static const char *TAG = "vl53l9_plat";

#define I2C_TIMEOUT_MS   100
#define MAX_WR_CHUNK     64          /* register writes larger than this are split */

static volatile uint32_t s_intr_edges;

static void IRAM_ATTR intr_isr(void *arg)
{
    (void)arg;
    s_intr_edges++;
}

uint32_t vl53l9_intr_count(void) { return s_intr_edges; }

/* ------------------------------------------------------------------ */
/* AP_CLK                                                              */
/* ------------------------------------------------------------------ */
#if CONFIG_VL53L9_APCLK_FROM_ESP
static esp_err_t apclk_start_ledc(int gpio, uint32_t hz)
{
    /* APB = 80 MHz, 1-bit resolution -> f = 80 MHz / (2 * div). 10 MHz and 20 MHz are exact. */
    ledc_timer_config_t t = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_1_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = hz,
        .clk_cfg         = LEDC_USE_APB_CLK,
    };
    esp_err_t err = ledc_timer_config(&t);
    if (err != ESP_OK) return err;

    ledc_channel_config_t c = {
        .gpio_num   = gpio,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 1,            /* 50 % at 1-bit resolution */
        .hpoint     = 0,
    };
    return ledc_channel_config(&c);
}
#endif

uint32_t vl53l9_measure_apclk_hz(vl53l9_platform_t *p)
{
    pcnt_unit_handle_t unit = NULL;
    pcnt_channel_handle_t chan = NULL;
    int count = 0;

    pcnt_unit_config_t ucfg = { .low_limit = -1, .high_limit = 32767 };
    if (pcnt_new_unit(&ucfg, &unit) != ESP_OK) return 0;

    pcnt_chan_config_t ccfg = { .edge_gpio_num = p->pin_apclk, .level_gpio_num = -1 };
    if (pcnt_new_channel(unit, &ccfg, &chan) != ESP_OK) goto out_unit;
    pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);

    pcnt_unit_enable(unit);
    pcnt_unit_clear_count(unit);
    pcnt_unit_start(unit);
    esp_rom_delay_us(2000);           /* 2 ms gate: 12 MHz -> 24000 counts (< 32767) */
    pcnt_unit_stop(unit);
    pcnt_unit_get_count(unit, &count);
    pcnt_unit_disable(unit);

    pcnt_del_channel(chan);
out_unit:
    pcnt_del_unit(unit);
    return (uint32_t)count * 500u;    /* counts per 2 ms -> Hz */
}

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */
esp_err_t vl53l9_platform_init(vl53l9_platform_t *p)
{
    memset(p, 0, sizeof(*p));
    p->pin_xshut = CONFIG_VL53L9_PIN_XSHUT;
    p->pin_intr  = CONFIG_VL53L9_PIN_INTR;
    p->pin_sync  = CONFIG_VL53L9_PIN_SYNC_IN;
    p->pin_apclk = CONFIG_VL53L9_PIN_AP_CLK;

    /* XSHUT: push-pull output, start LOW (sensor in HW standby) */
    gpio_config_t out = {
        .pin_bit_mask = 1ULL << p->pin_xshut,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(p->pin_xshut, 0);

    /* INTR: input, count edges (polarity not documented -> any edge) */
    gpio_config_t in = {
        .pin_bit_mask = 1ULL << p->pin_intr,
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    gpio_install_isr_service(0);
    gpio_isr_handler_add(p->pin_intr, intr_isr, NULL);

    /* SYNC_IN: not used here -> high impedance input (sensor runs autonomous) */
    if (p->pin_sync >= 0) {
        gpio_config_t s = { .pin_bit_mask = 1ULL << p->pin_sync, .mode = GPIO_MODE_INPUT };
        ESP_ERROR_CHECK(gpio_config(&s));
    }

#if CONFIG_VL53L9_APCLK_FROM_ESP
    ESP_LOGW(TAG, "Driving AP_CLK = %d Hz from GPIO%d (on-board oscillator must be disabled!)",
             CONFIG_VL53L9_APCLK_HZ, p->pin_apclk);
    ESP_ERROR_CHECK(apclk_start_ledc(p->pin_apclk, CONFIG_VL53L9_APCLK_HZ));
#else
    /* AP_CLK comes from the 12 MHz oscillator on the STEVAL. GPIO stays an input. */
    gpio_config_t a = { .pin_bit_mask = 1ULL << p->pin_apclk, .mode = GPIO_MODE_INPUT };
    ESP_ERROR_CHECK(gpio_config(&a));
#endif

    /* Diagnostic: idle level of SDA/SCL/INTR with ESP pull-ups OFF. With the STEVAL powered
     * and JP3 on 3V3 the external pull-ups must pull SDA/SCL high. 0 = board unpowered,
     * GND missing, JP3 wrong, or a line shorted. */
    {
        const int pins[] = { CONFIG_VL53L9_PIN_SDA, CONFIG_VL53L9_PIN_SCL };
        for (int i = 0; i < 2; i++) {
            gpio_reset_pin(pins[i]);
            gpio_set_direction(pins[i], GPIO_MODE_INPUT);
            gpio_set_pull_mode(pins[i], GPIO_FLOATING);
        }
        esp_rom_delay_us(100);
        int sda = gpio_get_level(CONFIG_VL53L9_PIN_SDA);
        int scl = gpio_get_level(CONFIG_VL53L9_PIN_SCL);
        /* same lines with weak internal pull-down: a real external pull-up still wins */
        for (int i = 0; i < 2; i++) gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
        esp_rom_delay_us(100);
        int sda_pd = gpio_get_level(CONFIG_VL53L9_PIN_SDA);
        int scl_pd = gpio_get_level(CONFIG_VL53L9_PIN_SCL);
        for (int i = 0; i < 2; i++) gpio_set_pull_mode(pins[i], GPIO_FLOATING);
        ESP_LOGI(TAG, "Idle levels: SDA=%d SCL=%d (with ESP pull-down: SDA=%d SCL=%d), INTR=%d",
                 sda, scl, sda_pd, scl_pd, gpio_get_level(p->pin_intr));
        if (!sda_pd || !scl_pd) {
            ESP_LOGE(TAG, "No external pull-up on %s%s -> STEVAL not powered / GND / JP3 / wiring",
                     sda_pd ? "" : "SDA ", scl_pd ? "" : "SCL");
        }
    }

    /* I2C master. Board already has 2.2k pull-ups on both sides of the level shifter. */
    i2c_master_bus_config_t bcfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_VL53L9_PIN_SDA,
        .scl_io_num = CONFIG_VL53L9_PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bcfg, &p->bus));

    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L9_I2C_ADDR_7BIT,
        .scl_speed_hz = CONFIG_VL53L9_I2C_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(p->bus, &dcfg, &p->dev));

    i2c_device_config_t ecfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = STEVAL_EEPROM_I2C_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(p->bus, &ecfg, &p->eeprom));

    ESP_LOGI(TAG, "I2C SDA=%d SCL=%d @ %d Hz, XSHUT=%d INTR=%d SYNC=%d AP_CLK=%d",
             CONFIG_VL53L9_PIN_SDA, CONFIG_VL53L9_PIN_SCL, CONFIG_VL53L9_I2C_HZ,
             p->pin_xshut, p->pin_intr, p->pin_sync, p->pin_apclk);
    return ESP_OK;
}

void vl53l9_set_xshut(vl53l9_platform_t *p, int level)
{
    gpio_set_level(p->pin_xshut, level ? 1 : 0);
}

/* ------------------------------------------------------------------ */
/* Register access                                                     */
/* ------------------------------------------------------------------ */
esp_err_t vl53l9_wr_multi(vl53l9_platform_t *p, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[2 + MAX_WR_CHUNK];
    while (len) {
        size_t n = len > MAX_WR_CHUNK ? MAX_WR_CHUNK : len;
        buf[0] = (uint8_t)(reg >> 8);       /* index: big endian */
        buf[1] = (uint8_t)(reg & 0xFF);
        memcpy(&buf[2], data, n);
        esp_err_t err = i2c_master_transmit(p->dev, buf, n + 2, I2C_TIMEOUT_MS);
        if (err != ESP_OK) return err;
        reg += n; data += n; len -= n;
    }
    return ESP_OK;
}

esp_err_t vl53l9_rd_multi(vl53l9_platform_t *p, uint16_t reg, uint8_t *data, size_t len)
{
    /* START/WRITE(index)/STOP + START/READ/STOP – required by DS14879 §4.2 for the
     * command register and harmless everywhere else. */
    uint8_t idx[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };
    esp_err_t err = i2c_master_transmit(p->dev, idx, 2, I2C_TIMEOUT_MS);
    if (err != ESP_OK) return err;
    return i2c_master_receive(p->dev, data, len, I2C_TIMEOUT_MS);
}

esp_err_t vl53l9_wr_u8(vl53l9_platform_t *p, uint16_t reg, uint8_t v)
{
    return vl53l9_wr_multi(p, reg, &v, 1);
}

esp_err_t vl53l9_wr_u32(vl53l9_platform_t *p, uint16_t reg, uint32_t v)
{
    uint8_t b[4] = { v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >> 24) & 0xFF };
    return vl53l9_wr_multi(p, reg, b, 4);
}

esp_err_t vl53l9_rd_u8(vl53l9_platform_t *p, uint16_t reg, uint8_t *v)
{
    return vl53l9_rd_multi(p, reg, v, 1);
}

esp_err_t vl53l9_rd_u32(vl53l9_platform_t *p, uint16_t reg, uint32_t *v)
{
    uint8_t b[4];
    esp_err_t err = vl53l9_rd_multi(p, reg, b, 4);
    if (err == ESP_OK) {
        *v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    }
    return err;
}

esp_err_t vl53l9_command(vl53l9_platform_t *p, uint8_t cmd, uint32_t timeout_ms, uint8_t *cmd_err)
{
    esp_err_t err = vl53l9_wr_u8(p, VL53L9_REG_COMMAND, cmd);
    if (err != ESP_OK) return err;

    TickType_t t0 = xTaskGetTickCount();
    uint8_t v = 0xFF;
    do {
        vTaskDelay(pdMS_TO_TICKS(1));
        err = vl53l9_rd_u8(p, VL53L9_REG_COMMAND, &v);
        if (err != ESP_OK) return err;
        if (v == 0x00) break;
    } while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms));

    if (cmd_err) {
        *cmd_err = 0xFF;
        vl53l9_rd_u8(p, VL53L9_REG_COMMAND_ERROR, cmd_err);
    }
    return (v == 0x00) ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------ */
/* EEPROM (M24C64, 16-bit memory address)                              */
/* ------------------------------------------------------------------ */
esp_err_t steval_eeprom_read(vl53l9_platform_t *p, uint16_t addr, uint8_t *data, size_t len)
{
    uint8_t a[2] = { (uint8_t)(addr >> 8), (uint8_t)(addr & 0xFF) };
    return i2c_master_transmit_receive(p->eeprom, a, 2, data, len, I2C_TIMEOUT_MS);
}
