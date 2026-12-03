/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

//C LIBS
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

//RTOS
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

//esp-idf libraries
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "sdkconfig.h"


//Components
#include "vl53l8cx_module.h"
#include "lsm6dsox.h"
#include "lumi_bsp.h"
#include "radar_module.h"
#include "barometer_module.h"
#include "imu_module.h"
#include "tof_module.h"
#include "light_sensor_module.h"
#include "telemetry.h"
#include "sensor_events.h"
#include "lumi_health.h"
#include "lumi_wifi.h"
#include "lumi_mqtt.h"
#include "lumi_ota.h"
#include "bmp580_module.h"
#include "vl53l9_module.h"
#if CONFIG_SENSOR_BMP580_EXAMPLE
#include "bmp580_example.h"
#endif


/*******************************************************************************
* APPLICATION MODE
*
*   1 = VL53L9 development mode: only the I2C0 bus, the VL53L8 re-address routine
*       and the VL53L9 frame task run. No WiFi, MQTT, telemetry, radar, IMU, baro,
*       light sensor, health or OTA. Frames go to the console as "#F,..." lines
*       (same format as VL53L9onESP, view with tools/view_frames.py).
*   0 = original MVP firmware (unchanged, see mvp_app_main() below). The VL53L9 is
*       only held in HW standby (XSHUT low) so the VL53L8 keeps 0x29 for itself.
********************************************************************************/
#define APP_VL53L9_ONLY                     1

/*******************************************************************************
* VL53L9 SETUP (kept here instead of sdkconfig for fast edit/flash cycles)
********************************************************************************/
// Pins: HW V0.4 "VL53L9 dev board breakout (J2)" from lumi_bsp.h.
// The VL53L9 shares I2C0 (GPIO_I2C0_SDA/SCL) with the VL53L8 and the VD6283.
#if APP_VL53L9_ONLY && !defined(CONFIG_LUMI_HW_V0_4)
#error "VL53L9 mode needs HW V0.4: menuconfig -> LUMI Board Support -> Hardware revision -> V0.4"
#endif
#define VL53L9_PIN_XSHUT                    GPIO_TOF_DEV_XSHUT   // GPIO16, STEVAL J2-5, low = HW standby
#define VL53L9_PIN_AP_CLK                   GPIO_TOF_DEV_AP_CLK  // GPIO41, STEVAL J2-4, 10 MHz from LEDC
#define VL53L9_PIN_INTR                     GPIO_TOF_DEV_INT     // GPIO15, STEVAL J2-6, input only (frames are polled)
#define VL53L9_PIN_SYNC_IN                  GPIO_TOF_DEV_SYNC_IN // GPIO37, STEVAL J2-7, high-Z (autonomous mode)

// I2C
#define VL53L9_I2C_ADDR                     0x29            // 7-bit, VL53L9 default
#define VL53L9_I2C_HZ                       400000          // sensor supports up to 1 MHz

// AP_CLK as in VL53L9onESP: STEVAL R25 fitted -> on-board 12 MHz oscillator off,
// the ESP generates the clock with LEDC (1-bit, APB 80 MHz -> 10 or 20 MHz exact)
#define VL53L9_APCLK_FROM_ESP               1
#define VL53L9_APCLK_HZ                     10000000        // only used if APCLK_FROM_ESP = 1
#define VL53L9_APCLK_ONBOARD_HZ             12000000        // STEVAL oscillator Y1
#define VL53L9_APCLK_LEDC_TIMER             LEDC_TIMER_0
#define VL53L9_APCLK_LEDC_CHANNEL           LEDC_CHANNEL_0

// Supplies reported to the ST core (STEVAL: AVDD = 2.8 V, IOVDD = 1.8 V)
#define VL53L9_VDDA                         VL53L9_MODULE_VDDA_2V8
#define VL53L9_VDDIO                        VL53L9_MODULE_VDDIO_1V8

// Ranging profile
#define VL53L9_BINNING                      2               // 2=54x42, 6=18x14, 8=12x10, 24=4x4
#define VL53L9_FRAME_PERIOD_MS              60         // 10..1000
#define VL53L9_EXPOSURE_MS                  30         // 1..30

// 1 = also read the amplitude plane and print "#A,<frame>,<w>,<h>,<hex>" before each "#F" line
// (doubles the I2C and serial load per frame). Host TNR uses it for its amplitude test.
#define VL53L9_EMIT_AMPLITUDE               1

// The "#C" OTP calibration line is printed after each sensor boot and then repeated every
// N frames (4.7 KB each), so a host that connects later still gets it. 0 = only at boot.
#define VL53L9_CALIB_REPEAT_FRAMES          50

// Frame output on the console. V0.4 has native USB only (USB-Serial-JTAG / CDC, no baud
// rate). Only relevant if the console is a UART: one 54x42 hex frame is ~9 KB, so 115200
// is too slow; the app then switches to this rate after boot. 0 = keep sdkconfig rate.
#define VL53L9_CONSOLE_BAUD                 0

// Task
#define VL53L9_TASK_STACK_SIZE              (4096)
#define VL53L9_TASK_PRIORITY                (tskIDLE_PRIORITY + 2)
#define VL53L9_TASK_CORE                    1
#define VL53L9_MAX_MISSED_FRAMES            5               // then full re-init (XSHUT + patch)

/*******************************************************************************
* VL53L8 RE-ADDRESSING
*
* VL53L8 and VL53L9 both answer at 0x29 after power-up. With the VL53L9 held in
* HW standby (XSHUT low) only the VL53L8 answers, and it is moved to
* VL53L8_NEW_I2C_ADDR. The new address is volatile in the VL53L8: it survives an
* ESP reset (handled: the routine then finds it already moved) but not a power
* cycle / LPn toggle.
********************************************************************************/
#define VL53L8_DEFAULT_I2C_ADDR             0x29            // 7-bit
#define VL53L8_NEW_I2C_ADDR                 0x30            // 7-bit, free on I2C0 (VD6283 0x20, STEVAL EEPROM 0x55)
#define VL53L8_I2C_HZ                       400000
#if defined(GPIO_TOF_LPN)
#define VL53L8_PIN_LPN                      GPIO_TOF_LPN    // GPIO47 on V0.4 (via level shifter)
#else
#define VL53L8_PIN_LPN                      GPIO_NUM_NC
#endif


#define IS_DEVELOPMENT 0
#define NO_PB


/*******************************************************************************
* Stack Size and Task Priority Definitions
********************************************************************************/
#define RADAR_INIT_START_TASK_STACK_SIZE    (configMINIMAL_STACK_SIZE * 4) 
#define RADAR_PROCESSING_TASK_STACK_SIZE    (configMINIMAL_STACK_SIZE * 4)
#define HEALTH_TASK_STACK_SIZE              (4096)
#define LIGHT_SENSOR_TASK_STACK_SIZE        (4096)
#define TOF_TASK_STACK_SIZE                 (6144)
#define IMU_TASK_STACK_SIZE                 (4096)
#define BARO_TASK_STACK_SIZE                (4096)
#define CONSUMER_TASK_STACK_SIZE            (6144)


//CORE 0

//CORE 1
#define RADAR_TASK_PRIORITY                 (configMAX_PRIORITIES - 1)
#define PROCESSING_TASK_PRIORITY            (configMAX_PRIORITIES - 2)

// TODO: delete Todolist (either create an issue or for small things use // TODO:)
/*******************************************************************************
* TO DOS
********************************************************************************/

//Check internal data calcu of VD Light sensor
// ADD Project version to device_config.h
// #define LIGHT_THRESHOLD 300  integrieren
// Datenlast besprechen (wenige Sensorwerte z.b IMU)
// Für echtes Rate Monotonic Sheduling müssten alle Task Perioden/ Deadlines vemessene werden ausgemessen 
// Health CPU problem


#if !APP_VL53L9_ONLY

/*******************************************************************************
* Global Variables
********************************************************************************/
static vl53l8cx_module_t     *s_tof   = NULL;
static vd6283_module_t       *s_light = NULL;
static lsm6dsox_handle_t     s_imu;



/*******************************************************************************
* ORIGINAL MVP FIRMWARE (APP_VL53L9_ONLY = 0)
********************************************************************************/
void app_main(void)
{
    /*******************************************************************************
    * Init System, Wifi and MQTT
    ********************************************************************************/

    // Check Firmeware Version Compatibility
    ESP_ERROR_CHECK_WITHOUT_ABORT(lumi_check_hw_sw_compatibility());
    
    // Init NVS
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    // Init event loop
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // Init Wifi
    ESP_ERROR_CHECK(lumi_wifi_init_sta());

    // Before MQTT starts, so tof/imu commands always see the stored config
    // TODO: Change that to be independent of order of inits
    tof_config_init();
    imu_config_init();

    if (telemetry_queue_create() == NULL) {
        ESP_LOGE("MAIN", "Failed to create telemetry queue");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
    ESP_ERROR_CHECK(telemetry_sync_time(lumi_wifi_is_connected));
    ESP_ERROR_CHECK(mqtt_start_task(telemetry_queue_get(), lumi_wifi_is_connected));

    // Init OTA
    //ESP_ERROR_CHECK(lumi_ota_init());

    /*******************************************************************************
    * Sensor Event Bus Init
    *
    * Must happen before tof_task (the event producer) and before imu_task /
    * baro_task (the event consumers) are created below, so no door-state
    * event can be posted before every subscriber is registered.
    ********************************************************************************/
    ESP_ERROR_CHECK(sensor_events_init());
    ESP_ERROR_CHECK(imu_events_subscribe());
    ESP_ERROR_CHECK(baro_events_subscribe());

    /*******************************************************************************
    * i2c Bus Init
    ********************************************************************************/

    // TEMP debug: raw idle levels before the I2C driver takes the pins.
    // Idle I2C lines must read 1 (pulled up). 0 = stuck low / no pull-up / rail off.
    gpio_config_t dbg_cfg = {
        .pin_bit_mask = (1ULL << GPIO_I2C0_SDA) | (1ULL << GPIO_I2C0_SCL) |
                        (1ULL << GPIO_I2C1_SDA) | (1ULL << GPIO_I2C1_SCL) |
                        (1ULL << GPIO_3V3_ANALOG_ENABLE),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&dbg_cfg);
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_LOGI("I2C_DBG", "I2C0 SDA(%d)=%d SCL(%d)=%d | I2C1 SDA(%d)=%d SCL(%d)=%d | 3V3_ANALOG_EN(%d)=%d",
             GPIO_I2C0_SDA, gpio_get_level(GPIO_I2C0_SDA),
             GPIO_I2C0_SCL, gpio_get_level(GPIO_I2C0_SCL),
             GPIO_I2C1_SDA, gpio_get_level(GPIO_I2C1_SDA),
             GPIO_I2C1_SCL, gpio_get_level(GPIO_I2C1_SCL),
             GPIO_3V3_ANALOG_ENABLE, gpio_get_level(GPIO_3V3_ANALOG_ENABLE));

#if defined(GPIO_TOF_DEV_XSHUT)
    // VL53L9 dev board shares 0x29 with the VL53L8: keep it in HW standby in this mode
    gpio_set_level(GPIO_TOF_DEV_XSHUT, 0);
    gpio_config_t l9_xshut = { .pin_bit_mask = 1ULL << GPIO_TOF_DEV_XSHUT, .mode = GPIO_MODE_OUTPUT };
    ESP_ERROR_CHECK(gpio_config(&l9_xshut));
    gpio_set_level(GPIO_TOF_DEV_XSHUT, 0);
#endif

    lumi_bsp_i2c_init();

    // TEMP debug: scan I2C0 (expect VL53L8CX @0x29, VD6283 @0x20)
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(lumi_i2c0_bus, addr, 50) == ESP_OK) {
            ESP_LOGI("I2C0_SCAN", "found device at 0x%02X", addr);
        }
    }
    ESP_LOGI("I2C0_SCAN", "scan done");

    /*******************************************************************************
    * SENSOR INIT
    ********************************************************************************/
    ESP_LOGI("MAIN", "Initializing Sensors");
    if (xSemaphoreTake(lumi_i2c0_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGE("MAIN", "Failed to lock I2C0 for sensor initialization");
        ESP_ERROR_CHECK(ESP_ERR_TIMEOUT);
    }
   
    ESP_ERROR_CHECK(init_vl53l8cx_with_retry(lumi_i2c0_bus, GPIO_NUM_NC, GPIO_TOF_INT, &s_tof));
    ESP_ERROR_CHECK(vl53l8cx_module_start_ranging(s_tof));
    ESP_ERROR_CHECK(vd6283_module_init(lumi_i2c0_bus, VD6283_I2C_ADDR_DEFAULT, &s_light));

    xSemaphoreGive(lumi_i2c0_mutex);

    if (xSemaphoreTake(lumi_i2c1_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGE("MAIN", "Failed to lock I2C1 for sensor initialization");
        ESP_ERROR_CHECK(ESP_ERR_TIMEOUT);
    }
    ESP_ERROR_CHECK(lsm6dsox_init_i2c(lumi_i2c1_bus, 0x6A, &s_imu));
    ESP_ERROR_CHECK(lsm6dsox_config_default(&s_imu));
#if defined(CONFIG_LUMI_HW_V0_4)
    // BMP581 replaces the BME690 on V0.4 -> baro_task integration follows later
#if CONFIG_SENSOR_BMP580_EXAMPLE
    bmp580_example_run(lumi_i2c1_bus, BMP580_I2C_ADDR_LOW, GPIO_PRESSURE_INT);
#endif
#else
    ESP_ERROR_CHECK(bme690_init(lumi_i2c1_bus));
#endif
    xSemaphoreGive(lumi_i2c1_mutex);

    if (xTaskCreatePinnedToCore(radar_init_start_task, "radar init and start task",
                                RADAR_INIT_START_TASK_STACK_SIZE, NULL,
                                RADAR_TASK_PRIORITY, &radar_task_handler, 1) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create radar_init_start_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
    vTaskDelay(pdMS_TO_TICKS(2000)); // Wait for radar to initialize

    /*******************************************************************************
    * Create Tasks
    *
    * The sensor tasks start only once MQTT is ready (connected to the broker and
    * the retained sensor state restored). mqtt_task does not drain the telemetry
    * queue before that, so tasks started earlier would fill it within seconds
    * and every further sample would log "telemetry: Queue full -> drop".
    ********************************************************************************/
   // wait for mqtt connection 

    while (!mqtt_is_ready()) {
        ESP_LOGI("MAIN", "Waiting for MQTT before starting sensor tasks");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI("MAIN", "Creating sensor tasks");

    if (xTaskCreatePinnedToCore(radar_processing_task,
                    "radar processing task",
                    RADAR_PROCESSING_TASK_STACK_SIZE,
                    NULL,
                    tskIDLE_PRIORITY + 2,
                    &processing_task_handler, 1) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create radar_processing_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    if (xTaskCreatePinnedToCore(health_task,
                    "health_task",
                    HEALTH_TASK_STACK_SIZE,
                    NULL,
                    tskIDLE_PRIORITY+2,
                    NULL, 0) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create health_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    if (xTaskCreatePinnedToCore(light_sensor_task,
                    "light_print", 
                    LIGHT_SENSOR_TASK_STACK_SIZE, 
                    s_light, 
                    tskIDLE_PRIORITY + 2, 
                    NULL, 1) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create light_sensor_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    if (xTaskCreate(tof_task,
                    "tof_task",
                    TOF_TASK_STACK_SIZE,
                    s_tof,
                    tskIDLE_PRIORITY + 2,
                    NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create tof_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    if (xTaskCreatePinnedToCore(imu_task,
                    "imu_task",
                    IMU_TASK_STACK_SIZE,
                    &s_imu,
                    tskIDLE_PRIORITY + 2,
                    NULL, 1) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create imu_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
/*
    if (xTaskCreatePinnedToCore(baro_task,
                    "baro_task",
                    BARO_TASK_STACK_SIZE,
                    NULL,
                    tskIDLE_PRIORITY + 2,
                    NULL, 1) != pdPASS) {
        ESP_LOGE("MAIN", "Failed to create baro_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
*/
}

#endif /* !APP_VL53L9_ONLY */


/*******************************************************************************
* VL53L9 DEVELOPMENT MODE
********************************************************************************/
#if APP_VL53L9_ONLY

static const char *TAG_L9 = "VL53L9_APP";

static vl53l9_module_t *s_l9 = NULL;
static char s_line[32 + VL53L9_MODULE_MAX_ZONES * 4 + 2];

/* ---------------------------------------------------------------------------
 * VL53L8: raw register access (16-bit index, page register 0x7FFF), so this
 * works before (and without) the VL53L8 firmware upload.
 * ------------------------------------------------------------------------- */
static esp_err_t l8_wr8(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t val)
{
    uint8_t b[3] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), val };
    return i2c_master_transmit(dev, b, sizeof(b), 100);
}

static esp_err_t l8_rd8(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t *val)
{
    uint8_t idx[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };
    return i2c_master_transmit_receive(dev, idx, sizeof(idx), val, 1, 100);
}

static esp_err_t l8_add(i2c_master_bus_handle_t bus, uint8_t addr, i2c_master_dev_handle_t *dev)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = VL53L8_I2C_HZ,
    };
    return i2c_master_bus_add_device(bus, &cfg, dev);
}

/* same check as vl53l8cx_is_alive(): device id 0xF0, revision 0x0C */
static bool l8_is_alive(i2c_master_bus_handle_t bus, uint8_t addr)
{
    i2c_master_dev_handle_t dev = NULL;
    if (l8_add(bus, addr, &dev) != ESP_OK) return false;
    uint8_t id = 0, rev = 0;
    esp_err_t err = l8_wr8(dev, 0x7FFF, 0x00);
    if (err == ESP_OK) err = l8_rd8(dev, 0x0000, &id);
    if (err == ESP_OK) err = l8_rd8(dev, 0x0001, &rev);
    l8_wr8(dev, 0x7FFF, 0x02);
    i2c_master_bus_rm_device(dev);
    ESP_LOGI(TAG_L9, "0x%02x: VL53L8 id=0x%02x rev=0x%02x (%s)", addr, id, rev, esp_err_to_name(err));
    return err == ESP_OK && id == 0xF0 && rev == 0x0C;
}

/* LPn low -> high: VL53L8 restarts from its boot state at 0x29 */
static void vl53l8_lpn_reset(void)
{
    if (VL53L8_PIN_LPN == GPIO_NUM_NC) return;
    gpio_config_t cfg = { .pin_bit_mask = 1ULL << VL53L8_PIN_LPN, .mode = GPIO_MODE_OUTPUT };
    gpio_set_level(VL53L8_PIN_LPN, 0);
    ESP_ERROR_CHECK(gpio_config(&cfg));
    gpio_set_level(VL53L8_PIN_LPN, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(VL53L8_PIN_LPN, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_LOGI(TAG_L9, "VL53L8 reset via LPn (GPIO%d)", VL53L8_PIN_LPN);
}

static bool i2c_present(i2c_master_bus_handle_t bus, uint8_t addr)
{
    return i2c_master_probe(bus, addr, 50) == ESP_OK;
}

/**
 * Precondition: VL53L9 XSHUT is LOW (vl53l9_module_create() does that).
 * Moves the VL53L8 from 0x29 to VL53L8_NEW_I2C_ADDR and checks that 0x29 is free.
 */
static esp_err_t vl53l8_move_away_from_0x29(i2c_master_bus_handle_t bus, SemaphoreHandle_t mutex)
{
    if (xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t ret = ESP_OK;

    bool at_default = i2c_present(bus, VL53L8_DEFAULT_I2C_ADDR);
    bool at_new     = i2c_present(bus, VL53L8_NEW_I2C_ADDR);
    ESP_LOGI(TAG_L9, "VL53L9 in standby. ACK at 0x%02x: %s, at 0x%02x: %s",
             VL53L8_DEFAULT_I2C_ADDR, at_default ? "yes" : "no",
             VL53L8_NEW_I2C_ADDR, at_new ? "yes" : "no");

    if (!at_default) {
        if (at_new && l8_is_alive(bus, VL53L8_NEW_I2C_ADDR)) {
            ESP_LOGI(TAG_L9, "VL53L8 already at 0x%02x (kept from before the ESP reset)", VL53L8_NEW_I2C_ADDR);
        } else {
            ESP_LOGW(TAG_L9, "no VL53L8 found - 0x29 is free, continuing with the VL53L9 only");
        }
        goto out;
    }

    if (!l8_is_alive(bus, VL53L8_DEFAULT_I2C_ADDR)) {
        ESP_LOGE(TAG_L9, "device at 0x29 is not a VL53L8 - is VL53L9 XSHUT really low? (wiring / pin)");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (at_new) {
        ESP_LOGE(TAG_L9, "target address 0x%02x already used by another device", VL53L8_NEW_I2C_ADDR);
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }

    /* sequence of vl53l8cx_set_i2c_address(): page 0, write new 7-bit address to 0x0004,
     * then page 2 - this last write already goes to the NEW address. */
    i2c_master_dev_handle_t old_dev = NULL, new_dev = NULL;
    ret = l8_add(bus, VL53L8_DEFAULT_I2C_ADDR, &old_dev);
    if (ret == ESP_OK) ret = l8_add(bus, VL53L8_NEW_I2C_ADDR, &new_dev);
    if (ret == ESP_OK) ret = l8_wr8(old_dev, 0x7FFF, 0x00);
    if (ret == ESP_OK) ret = l8_wr8(old_dev, 0x0004, VL53L8_NEW_I2C_ADDR);
    if (ret == ESP_OK) ret = l8_wr8(new_dev, 0x7FFF, 0x02);
    if (old_dev) i2c_master_bus_rm_device(old_dev);
    if (new_dev) i2c_master_bus_rm_device(new_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_L9, "VL53L8 address change failed: %s", esp_err_to_name(ret));
        goto out;
    }
    if (!l8_is_alive(bus, VL53L8_NEW_I2C_ADDR)) {
        ESP_LOGE(TAG_L9, "VL53L8 does not answer at 0x%02x after the change", VL53L8_NEW_I2C_ADDR);
        ret = ESP_FAIL;
        goto out;
    }
    ESP_LOGI(TAG_L9, "VL53L8 moved 0x%02x -> 0x%02x", VL53L8_DEFAULT_I2C_ADDR, VL53L8_NEW_I2C_ADDR);

out:
    /* the VL53L9 may only be released if 0x29 is free now */
    if (ret == ESP_OK && i2c_present(bus, VL53L9_I2C_ADDR)) {
        ESP_LOGE(TAG_L9, "0x%02x still answers with the VL53L9 in standby", VL53L9_I2C_ADDR);
        ret = ESP_ERR_INVALID_STATE;
    }
    xSemaphoreGive(mutex);
    return ret;
}

/* ---------------------------------------------------------------------------
 * Frame output: "#F,<frame>,<w>,<h>,<temp_c>,<w*h x 4 hex digits>\n"
 * (as VL53L9onESP -> tools/view_frames.py, but bit 15 = long-range flag is kept)
 * Optional "#A,<frame>,<w>,<h>,<hex>" amplitude line, once per boot "#C,<hex>" OTP data.
 * ------------------------------------------------------------------------- */
static const char s_hx[] = "0123456789abcdef";

static char *hex_u16(char *o, const uint16_t *v, int n)
{
    for (int i = 0; i < n; i++) {
        uint16_t x = v[i];
        *o++ = s_hx[(x >> 12) & 0xF]; *o++ = s_hx[(x >> 8) & 0xF];
        *o++ = s_hx[(x >> 4) & 0xF];  *o++ = s_hx[x & 0xF];
    }
    return o;
}

/* Distance values keep bit 15 (long-range flag, STEP4/5; 0 = STEPC), the host masks it.
 * With VL53L9_EMIT_AMPLITUDE the "#A" line (same layout, amplitude) comes first. */
static void emit_frame(const vl53l9_frame_t *f)
{
    const int zones = f->width * f->height;
    int n;
    char *o;
    if (f->amplitude) {
        n = snprintf(s_line, 32, "#A,%" PRIu32 ",%u,%u,", f->frame_counter, f->width, f->height);
        o = hex_u16(s_line + n, f->amplitude, zones);
        *o++ = '\n';
        fwrite(s_line, 1, o - s_line, stdout);
    }
    n = snprintf(s_line, 32, "#F,%" PRIu32 ",%u,%u,%d,",
                 f->frame_counter, f->width, f->height, f->temperature_c);
    o = hex_u16(s_line + n, f->distance_mm, zones);
    *o++ = '\n';
    fwrite(s_line, 1, o - s_line, stdout);
    fflush(stdout);
}

/* OTP calibration data for the host post-processing (TN1641):
 * "#C,<2332 bytes as lowercase hex, read order>\n". Read once per boot (STANDBY only),
 * then re-printed from the cache every VL53L9_CALIB_REPEAT_FRAMES frames, so a host that
 * (re)connects after the boot still gets it. */
static uint8_t s_calib[VL53L9_MODULE_CALIB_DATA_BYTES];
static bool s_calib_valid = false;

static void print_calib(void)
{
    if (!s_calib_valid) return;
    _Static_assert(sizeof(s_line) >= 3 + 2 * VL53L9_MODULE_CALIB_DATA_BYTES + 1, "s_line too small");
    char *o = s_line;
    *o++ = '#'; *o++ = 'C'; *o++ = ',';
    for (size_t i = 0; i < sizeof(s_calib); i++) {
        *o++ = s_hx[s_calib[i] >> 4];
        *o++ = s_hx[s_calib[i] & 0xF];
    }
    *o++ = '\n';
    fwrite(s_line, 1, o - s_line, stdout);
    fflush(stdout);
}

static void emit_calib(vl53l9_module_t *l9)
{
    esp_err_t err = vl53l9_module_get_calib_data(l9, s_calib);
    s_calib_valid = (err == ESP_OK);
    if (!s_calib_valid) {
        ESP_LOGW(TAG_L9, "calibration data not read (%s), no #C line", esp_err_to_name(err));
        return;
    }
    fflush(stdout);
    print_calib();
}

static void console_set_baud(uint32_t baud)
{
#if CONFIG_ESP_CONSOLE_UART
    if (baud == 0) return;
    ESP_LOGW(TAG_L9, "console switches to %" PRIu32 " baud now", baud);
    fflush(stdout);
    uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
    uart_set_baudrate(CONFIG_ESP_CONSOLE_UART_NUM, baud);
#else
    (void)baud;   /* USB-Serial-JTAG / USB-CDC: no baud rate */
#endif
}

/* ---------------------------------------------------------------------------
 * VL53L9 task: boot, start, deliver frames. No MQTT / telemetry.
 * A laser-driver fault needs a full sensor reboot (UM3683), so every retry
 * starts with an XSHUT reset + patch upload.
 * ------------------------------------------------------------------------- */
static void vl53l9_task(void *arg)
{
    vl53l9_module_t *l9 = (vl53l9_module_t *)arg;
    const vl53l9_ranging_config_t rc = {
        .binning         = VL53L9_BINNING,
        .frame_period_ms = VL53L9_FRAME_PERIOD_MS,
        .exposure_ms     = VL53L9_EXPOSURE_MS,
    };
    const uint32_t timeout_ms = 2U * VL53L9_FRAME_PERIOD_MS + 200U;
    vl53l9_frame_t frame;
    vl53l9_module_set_read_amplitude(l9, VL53L9_EMIT_AMPLITUDE);

    for (int attempt = 1;; attempt++) {
        ESP_LOGI(TAG_L9, "=== VL53L9 attempt %d ===", attempt);
        vl53l9_module_power_on(l9);                       // XSHUT low -> high, AP_CLK already running

        bool booted = vl53l9_module_boot(l9) == ESP_OK;
        if (booted) emit_calib(l9);                       // STANDBY: OTP calibration -> "#C,..."
        if (booted && vl53l9_module_start(l9, &rc) == ESP_OK) {
            uint32_t misses = 0;
            uint32_t calib_frames = 0;
            while (misses < VL53L9_MAX_MISSED_FRAMES) {
                esp_err_t err = vl53l9_module_read_frame(l9, timeout_ms, &frame);
                if (err == ESP_OK) {
                    misses = 0;
                    emit_frame(&frame);
                    if (VL53L9_CALIB_REPEAT_FRAMES > 0 && ++calib_frames >= VL53L9_CALIB_REPEAT_FRAMES) {
                        calib_frames = 0;
                        print_calib();
                    }
                } else if (err == ESP_ERR_TIMEOUT) {
                    misses++;
                    ESP_LOGW(TAG_L9, "no FRAME_READY within %" PRIu32 " ms (%" PRIu32 "/%d)",
                             timeout_ms, misses, VL53L9_MAX_MISSED_FRAMES);
                    vl53l9_module_log_status(l9, "timeout");
                }
                // ESP_FAIL (I2C error while reading): frame dropped, keep going
            }
            ESP_LOGE(TAG_L9, "giving up on this stream: check 3V3 supply (laser peaks ~1 A) and status above");
            vl53l9_module_stop(l9);
        }
        vl53l9_module_log_status(l9, "failed, retry in 3 s");
        vl53l9_module_power_off(l9);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void app_main(void)
{
    // Check Firmware Version Compatibility
    ESP_ERROR_CHECK_WITHOUT_ABORT(lumi_check_hw_sw_compatibility());

    /*******************************************************************************
    * i2c Bus Init (I2C0: VL53L8 + VL53L9 + VD6283, I2C1 stays idle)
    ********************************************************************************/
    lumi_bsp_i2c_init();

    /*******************************************************************************
    * VL53L9: XSHUT low (off), AP_CLK running, device registered - no bus traffic yet
    ********************************************************************************/
    const vl53l9_module_config_t l9_cfg = {
        .bus            = lumi_i2c0_bus,
        .bus_mutex      = lumi_i2c0_mutex,
        .i2c_addr       = VL53L9_I2C_ADDR,
        .i2c_hz         = VL53L9_I2C_HZ,
        .pin_xshut      = VL53L9_PIN_XSHUT,
        .pin_intr       = VL53L9_PIN_INTR,
        .pin_sync       = VL53L9_PIN_SYNC_IN,
        .pin_apclk      = VL53L9_PIN_AP_CLK,
        .apclk_from_esp = VL53L9_APCLK_FROM_ESP,
        .ext_clock_hz   = VL53L9_APCLK_FROM_ESP ? VL53L9_APCLK_HZ : VL53L9_APCLK_ONBOARD_HZ,
        .ledc_timer     = VL53L9_APCLK_LEDC_TIMER,
        .ledc_channel   = VL53L9_APCLK_LEDC_CHANNEL,
        .vdda           = VL53L9_VDDA,
        .vddio          = VL53L9_VDDIO,
    };
    ESP_ERROR_CHECK(vl53l9_module_create(&l9_cfg, &s_l9));
    vTaskDelay(pdMS_TO_TICKS(10));                        // VL53L9 releases the bus

    /*******************************************************************************
    * VL53L8: 0x29 -> VL53L8_NEW_I2C_ADDR while the VL53L9 is in standby
    ********************************************************************************/
    vl53l8_lpn_reset();                                   // VL53L8 back to 0x29 (if LPn is wired)
    esp_err_t err = vl53l8_move_away_from_0x29(lumi_i2c0_bus, lumi_i2c0_mutex);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_L9, "address conflict on 0x29 not resolved (%s) - VL53L9 stays off", esp_err_to_name(err));
        return;                                           // VL53L9 XSHUT stays low
    }

    /*******************************************************************************
    * VL53L9 frame task
    ********************************************************************************/
    console_set_baud(VL53L9_CONSOLE_BAUD);

    if (xTaskCreatePinnedToCore(vl53l9_task,
                    "vl53l9_task",
                    VL53L9_TASK_STACK_SIZE,
                    s_l9,
                    VL53L9_TASK_PRIORITY,
                    NULL, VL53L9_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG_L9, "Failed to create vl53l9_task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
}

#endif /* APP_VL53L9_ONLY */
