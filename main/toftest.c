/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/*
 * Standalone bring-up test for the VL53L8CX ToF sensor on I2C0 (HW V0.4).
 *
 * Built INSTEAD of main.c when CONFIG_LUMI_TOF_STANDALONE_TEST=y
 * (menuconfig -> IGC Device Configuration -> Debugging). No WiFi, MQTT,
 * radar or other sensors, only the I2C0 bus and the ToF.
 *
 * Steps (each one only runs if the previous one passed):
 *   1. Raw pin check: idle level of SDA/SCL, once without and once with the
 *      internal pull-ups. Tells "no pull-up" apart from "line held low".
 *   2. Bus recovery: if SDA is stuck low, clock SCL 9 times + STOP.
 *   3. Create the I2C0 master bus and scan all addresses.
 *   4. Talk to the VL53L8CX at 0x29 directly (16-bit register addressing):
 *      read DEVICE_ID (expect 0xF0) and REVISION_ID (expect 0x0C).
 *   5. Full ULD init (firmware upload) via vl53l8cx_module and print a few
 *      ranging frames.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include "lumi_bsp.h"
#include "vl53l8cx_module.h"

static const char *TAG = "TOF_TEST";

#define TOF_SDA                 GPIO_I2C0_SDA
#define TOF_SCL                 GPIO_I2C0_SCL
#define TOF_ADDR                VL53L8CX_I2C_ADDR_7BIT  // 0x29

/* Low speed for the raw checks; the ULD init in step 5 uses its own 400 kHz. */
#define TEST_I2C_SPEED_HZ       100000
#define TEST_I2C_TIMEOUT_MS     100

/* Use the ESP32 internal pull-ups (~45 kOhm) on the bus. Weak, but enough at
 * 100 kHz to tell whether missing external pull-ups are the problem. */
#define TEST_USE_INTERNAL_PULLUP true

#define VL53L8CX_REG_PAGE       0x7FFF
#define VL53L8CX_REG_DEVICE_ID  0x0000
#define VL53L8CX_REG_REV_ID     0x0001
#define VL53L8CX_DEVICE_ID      0xF0
#define VL53L8CX_REV_ID         0x0C

#define RANGING_FRAMES          10

/* Wait at least `ms` milliseconds (pdMS_TO_TICKS rounds down to 0 for short
 * delays at CONFIG_FREERTOS_HZ=100). */
static void delay_ms(uint32_t ms)
{
    TickType_t ticks = (ms + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS;
    vTaskDelay(ticks + 1);
}

/* -------------------------------------------------------------------------- */
/* Step 1: raw pin levels                                                     */
/* -------------------------------------------------------------------------- */

static void read_lines(bool pullup, int *sda, int *scl)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << TOF_SDA) | (1ULL << TOF_SCL),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    delay_ms(2);
    *sda = gpio_get_level(TOF_SDA);
    *scl = gpio_get_level(TOF_SCL);
}

/* Returns true if both lines idle high with the external pull-ups alone. */
static bool check_lines(void)
{
    int sda_ext, scl_ext, sda_int, scl_int;
    read_lines(false, &sda_ext, &scl_ext);
    read_lines(true,  &sda_int, &scl_int);

    ESP_LOGI(TAG, "[1] SDA(GPIO%d): ext-only=%d, with-int-PU=%d", TOF_SDA, sda_ext, sda_int);
    ESP_LOGI(TAG, "[1] SCL(GPIO%d): ext-only=%d, with-int-PU=%d", TOF_SCL, scl_ext, scl_int);

    const struct { const char *name; int ext; int in; } l[] = {
        { "SDA", sda_ext, sda_int }, { "SCL", scl_ext, scl_int },
    };
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        if (l[i].ext == 1) {
            continue;
        }
        ok = false;
        if (l[i].in == 1) {
            ESP_LOGE(TAG, "[1] %s floats: NO external pull-up (missing resistor or pull-up rail off)", l[i].name);
        } else {
            ESP_LOGE(TAG, "[1] %s held LOW even with internal pull-up: short to GND, "
                          "unpowered level shifter/device clamping it, or a slave stuck mid-transfer", l[i].name);
        }
    }
    if (ok) {
        ESP_LOGI(TAG, "[1] Both lines idle HIGH -> external pull-ups OK");
    }
    return ok;
}

/* -------------------------------------------------------------------------- */
/* Step 2: bus recovery                                                       */
/* -------------------------------------------------------------------------- */

/* A slave that was reset mid-read can hold SDA low forever. Clocking SCL up
 * to 9 times lets it finish its byte and release SDA, then send a STOP. */
static void bus_recover(void)
{
    gpio_set_direction(TOF_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(TOF_SCL, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(TOF_SDA, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(TOF_SCL, GPIO_PULLUP_ONLY);
    gpio_set_level(TOF_SDA, 1);
    gpio_set_level(TOF_SCL, 1);
    esp_rom_delay_us(10);

    if (gpio_get_level(TOF_SDA) == 1) {
        ESP_LOGI(TAG, "[2] SDA is high, no recovery needed");
        return;
    }

    ESP_LOGW(TAG, "[2] SDA stuck low -> clocking SCL to release it");
    for (int i = 0; i < 9 && gpio_get_level(TOF_SDA) == 0; i++) {
        gpio_set_level(TOF_SCL, 0);
        esp_rom_delay_us(5);
        gpio_set_level(TOF_SCL, 1);
        esp_rom_delay_us(5);
    }
    /* STOP: SDA low -> high while SCL is high */
    gpio_set_level(TOF_SCL, 0);
    gpio_set_level(TOF_SDA, 0);
    esp_rom_delay_us(5);
    gpio_set_level(TOF_SCL, 1);
    esp_rom_delay_us(5);
    gpio_set_level(TOF_SDA, 1);
    esp_rom_delay_us(5);

    ESP_LOGI(TAG, "[2] after recovery: SDA=%d SCL=%d",
             gpio_get_level(TOF_SDA), gpio_get_level(TOF_SCL));
}

/* -------------------------------------------------------------------------- */
/* Step 2b: manual line toggling + bit-banged probe (no IDF I2C driver)        */
/* -------------------------------------------------------------------------- */

/* Pins are open-drain outputs here: level 1 = release (pull-up), 0 = drive low */

/* Release a line and return the time in us until it reads high, -1 if never. */
static int release_and_time_rise(gpio_num_t pin, int max_us)
{
    gpio_set_level(pin, 1);
    for (int us = 0; us <= max_us; us++) {
        if (gpio_get_level(pin)) {
            return us;
        }
        esp_rom_delay_us(1);
    }
    return -1;
}

static bool line_test(gpio_num_t pin, const char *name)
{
    gpio_set_level(pin, 0);
    esp_rom_delay_us(20);
    int low = gpio_get_level(pin);
    int rise = release_and_time_rise(pin, 2000);

    if (low != 0) {
        ESP_LOGE(TAG, "[2b] %s: ESP32 drives it low but it reads 1 -> pin not connected to the "
                      "net, or a strong driver / push-pull shifter holds it high", name);
        return false;
    }
    if (rise < 0) {
        ESP_LOGE(TAG, "[2b] %s: stays LOW after release (>2 ms) -> something latches it low "
                      "(level shifter / slave clamping)", name);
        return false;
    }
    ESP_LOGI(TAG, "[2b] %s: can be pulled low, rises in <=%d us %s", name, rise,
             rise > 3 ? "(SLOW: pull-up too weak or bus capacitance too high)" : "(OK)");
    return true;
}

#define BB_HALF_US  50   /* ~10 kHz */

/* Release SCL and wait for it to go high (handles clock stretching). */
static bool bb_scl_high(void)
{
    int t = release_and_time_rise(TOF_SCL, 5000);
    if (t < 0) {
        ESP_LOGE(TAG, "[2b] SCL held low >5 ms by a slave (clock stretching never ends)");
        return false;
    }
    if (t > 20) {
        ESP_LOGW(TAG, "[2b] SCL stretched for %d us", t);
    }
    return true;
}

/* Send START + address byte (write), return 0 = ACK, 1 = NACK, -1 = bus error. */
static int bb_probe(uint8_t addr7)
{
    uint8_t byte = (uint8_t)(addr7 << 1);
    int ack;

    /* START: SDA falls while SCL high */
    gpio_set_level(TOF_SDA, 1);
    if (!bb_scl_high()) return -1;
    esp_rom_delay_us(BB_HALF_US);
    gpio_set_level(TOF_SDA, 0);
    esp_rom_delay_us(BB_HALF_US);
    gpio_set_level(TOF_SCL, 0);

    for (int bit = 7; bit >= 0; bit--) {
        gpio_set_level(TOF_SDA, (byte >> bit) & 1);
        esp_rom_delay_us(BB_HALF_US);
        if (!bb_scl_high()) return -1;
        esp_rom_delay_us(BB_HALF_US);
        if (((byte >> bit) & 1) && gpio_get_level(TOF_SDA) == 0) {
            ESP_LOGW(TAG, "[2b] arbitration: SDA low while sending 1 (bit %d)", bit);
        }
        gpio_set_level(TOF_SCL, 0);
    }

    /* ACK clock: release SDA, slave pulls it low for ACK */
    gpio_set_level(TOF_SDA, 1);
    esp_rom_delay_us(BB_HALF_US);
    if (!bb_scl_high()) return -1;
    esp_rom_delay_us(BB_HALF_US / 2);
    ack = gpio_get_level(TOF_SDA);
    esp_rom_delay_us(BB_HALF_US / 2);
    gpio_set_level(TOF_SCL, 0);

    /* STOP: SDA rises while SCL high */
    gpio_set_level(TOF_SDA, 0);
    esp_rom_delay_us(BB_HALF_US);
    if (!bb_scl_high()) return -1;
    esp_rom_delay_us(BB_HALF_US);
    gpio_set_level(TOF_SDA, 1);
    esp_rom_delay_us(BB_HALF_US);

    return ack;
}

static void bitbang_diag(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << TOF_SDA) | (1ULL << TOF_SCL),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_DISABLE,   /* external pull-ups only */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(TOF_SDA, 1);
    gpio_set_level(TOF_SCL, 1);
    esp_rom_delay_us(50);

    /* Reference: same test on the I2C1 pins (no level shifter). If these fail
     * too, the test itself is wrong, not the I2C0 hardware. */
    gpio_config_t ref_cfg = cfg;
    ref_cfg.pin_bit_mask = (1ULL << GPIO_I2C1_SDA) | (1ULL << GPIO_I2C1_SCL);
    gpio_config(&ref_cfg);
    gpio_set_level(GPIO_I2C1_SDA, 1);
    gpio_set_level(GPIO_I2C1_SCL, 1);
    line_test(GPIO_I2C1_SDA, "reference I2C1 SDA(GPIO4)");
    line_test(GPIO_I2C1_SCL, "reference I2C1 SCL(GPIO5)");
    gpio_reset_pin(GPIO_I2C1_SDA);
    gpio_reset_pin(GPIO_I2C1_SCL);

    bool sda_ok = line_test(TOF_SDA, "SDA");
    bool scl_ok = line_test(TOF_SCL, "SCL");
    if (!sda_ok || !scl_ok) {
        /* Retry with maximum drive strength (~40 mA). If it works now,
         * something is actively fighting the pin with a few mA to ~20 mA. */
        gpio_set_drive_capability(TOF_SDA, GPIO_DRIVE_CAP_3);
        gpio_set_drive_capability(TOF_SCL, GPIO_DRIVE_CAP_3);
        ESP_LOGW(TAG, "[2b] retry with max drive strength:");
        sda_ok = line_test(TOF_SDA, "SDA");
        scl_ok = line_test(TOF_SCL, "SCL");
    }
    if (!sda_ok || !scl_ok) {
        ESP_LOGW(TAG, "[2b] HOLDING SDA+SCL LOW for 30 s -> measure now with a multimeter:");
        ESP_LOGW(TAG, "[2b]   ESP side : GPIO8/GPIO9 (TCA9406 U8 pin 1 SDA_B / pin 8 SCL_B)");
        ESP_LOGW(TAG, "[2b]   1V8 side : U8 pin 4 SDA_A / pin 5 SCL_A");
        ESP_LOGW(TAG, "[2b]   supplies : U8 pin 3 VCCA (1V8), pin 7 VCCB (3V3), pin 6 OE (=1V8)");
        gpio_set_level(TOF_SDA, 0);
        gpio_set_level(TOF_SCL, 0);
        for (int s = 30; s > 0; s -= 5) {
            ESP_LOGW(TAG, "[2b]   holding... %2d s left (SDA reads %d, SCL reads %d)",
                     s, gpio_get_level(TOF_SDA), gpio_get_level(TOF_SCL));
            delay_ms(5000);
        }
        gpio_set_level(TOF_SDA, 1);
        gpio_set_level(TOF_SCL, 1);
        gpio_set_drive_capability(TOF_SDA, GPIO_DRIVE_CAP_DEFAULT);
        gpio_set_drive_capability(TOF_SCL, GPIO_DRIVE_CAP_DEFAULT);
        return;
    }

    const uint8_t addrs[] = { TOF_ADDR, 0x20 };
    for (size_t i = 0; i < sizeof(addrs); i++) {
        int r = bb_probe(addrs[i]);
        ESP_LOGI(TAG, "[2b] bit-bang probe 0x%02X: %s", addrs[i],
                 r == 0 ? "ACK" : r == 1 ? "NACK (no device answers)" : "BUS ERROR");
    }

    /* Hand pins back in idle state before the IDF driver takes them */
    gpio_set_level(TOF_SDA, 1);
    gpio_set_level(TOF_SCL, 1);
}

/* -------------------------------------------------------------------------- */
/* Step 3: bus + scan                                                         */
/* -------------------------------------------------------------------------- */

static esp_err_t bus_create(i2c_master_bus_handle_t *bus)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port                     = I2C_NUM_0,
        .sda_io_num                   = TOF_SDA,
        .scl_io_num                   = TOF_SCL,
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = TEST_USE_INTERNAL_PULLUP,
    };
    return i2c_new_master_bus(&cfg, bus);
}

static int bus_scan(i2c_master_bus_handle_t bus)
{
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(bus, addr, TEST_I2C_TIMEOUT_MS) == ESP_OK) {
            ESP_LOGI(TAG, "[3] found device at 0x%02X%s", addr,
                     addr == TOF_ADDR ? "  <- VL53L8CX" :
                     addr == 0x20     ? "  <- VD6283 (light)" : "");
            found++;
        }
    }
    ESP_LOGI(TAG, "[3] scan done, %d device(s)", found);
    return found;
}

/* -------------------------------------------------------------------------- */
/* Step 4: raw VL53L8CX register access                                       */
/* -------------------------------------------------------------------------- */

static esp_err_t tof_wr8(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t val)
{
    uint8_t buf[3] = { reg >> 8, reg & 0xFF, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), TEST_I2C_TIMEOUT_MS);
}

static esp_err_t tof_rd8(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t *val)
{
    uint8_t addr[2] = { reg >> 8, reg & 0xFF };
    return i2c_master_transmit_receive(dev, addr, sizeof(addr), val, 1, TEST_I2C_TIMEOUT_MS);
}

/* Same sequence as ST's vl53l8cx_is_alive(). */
static esp_err_t tof_check_id(i2c_master_bus_handle_t bus)
{
    esp_err_t err = i2c_master_probe(bus, TOF_ADDR, TEST_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[4] no ACK at 0x%02X (%s)", TOF_ADDR, esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = TOF_ADDR,
        .scl_speed_hz    = TEST_I2C_SPEED_HZ,
    };
    i2c_master_dev_handle_t dev;
    err = i2c_master_bus_add_device(bus, &dev_cfg, &dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t dev_id = 0, rev_id = 0;
    err = tof_wr8(dev, VL53L8CX_REG_PAGE, 0x00);
    if (err == ESP_OK) err = tof_rd8(dev, VL53L8CX_REG_DEVICE_ID, &dev_id);
    if (err == ESP_OK) err = tof_rd8(dev, VL53L8CX_REG_REV_ID, &rev_id);
    esp_err_t err2 = tof_wr8(dev, VL53L8CX_REG_PAGE, 0x02);
    if (err == ESP_OK) err = err2;
    i2c_master_bus_rm_device(dev);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[4] register access failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "[4] DEVICE_ID=0x%02X (expect 0x%02X), REV_ID=0x%02X (expect 0x%02X)",
             dev_id, VL53L8CX_DEVICE_ID, rev_id, VL53L8CX_REV_ID);
    if (dev_id != VL53L8CX_DEVICE_ID || rev_id != VL53L8CX_REV_ID) {
        ESP_LOGE(TAG, "[4] unexpected ID -> wrong device at 0x29 or corrupted reads");
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/* Step 5: full ULD init + ranging                                            */
/* -------------------------------------------------------------------------- */

static void tof_ranging(i2c_master_bus_handle_t bus)
{
    vl53l8cx_module_t *tof = NULL;
    /* LPn is hard-wired to IOVDD on V0.4 -> no GPIO. INT polled. */
    if (vl53l8cx_module_init(bus, GPIO_NUM_NC, GPIO_NUM_NC, &tof) != ESP_OK) {
        ESP_LOGE(TAG, "[5] ULD init (firmware upload) failed");
        return;
    }
    if (vl53l8cx_module_start_ranging(tof) != ESP_OK) {
        ESP_LOGE(TAG, "[5] start ranging failed");
        return;
    }

    static vl53l8cx_data_t data;  // large, keep off the stack
    for (int frame = 0; frame < RANGING_FRAMES; frame++) {
        int waited = 0;
        while (!vl53l8cx_module_data_ready(tof)) {
            delay_ms(10);
            if (++waited > 300) {
                ESP_LOGE(TAG, "[5] no data ready after 3 s");
                return;
            }
        }
        if (vl53l8cx_module_get_data(tof, &data) != ESP_OK) {
            ESP_LOGE(TAG, "[5] get_data failed");
            return;
        }

        int side = (data.nb_zones == 64) ? 8 : 4;
        printf("frame %d, %d zones, distance mm (target 0):\n", frame, data.nb_zones);
        for (int row = 0; row < side; row++) {
            for (int col = 0; col < side; col++) {
                int zone = row * side + col;
                printf("%6d", data.distance_mm[zone * VL53L8CX_NB_TARGET_PER_ZONE]);
            }
            printf("\n");
        }
    }
    vl53l8cx_module_stop_ranging(tof);
    ESP_LOGI(TAG, "[5] ranging OK");
}

/* -------------------------------------------------------------------------- */

void app_main(void)
{
    ESP_LOGI(TAG, "=== VL53L8CX standalone test, I2C0 SDA=GPIO%d SCL=GPIO%d ===", TOF_SDA, TOF_SCL);

    bool lines_ok = check_lines();
    bus_recover();
    bitbang_diag();
    if (!lines_ok) {
        ESP_LOGW(TAG, "Line check failed, trying the bus anyway (internal pull-ups %s)",
                 TEST_USE_INTERNAL_PULLUP ? "on" : "off");
    }

    i2c_master_bus_handle_t bus;
    esp_err_t err = bus_create(&bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[3] i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return;
    }

    if (bus_scan(bus) == 0) {
        ESP_LOGE(TAG, "No device answers on I2C0 -> stop here, fix the bus (see step 1)");
        return;
    }

    if (tof_check_id(bus) != ESP_OK) {
        return;
    }

    tof_ranging(bus);
    ESP_LOGI(TAG, "=== test finished ===");
}
