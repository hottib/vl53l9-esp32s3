/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <inttypes.h>
#include <stdio.h>

#include "bus_diagnostics.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"


#include "lumi_bsp.h"
#include "xensiv_bgt60trxx_esp.h"
#include "bgt60tr13_presence.h"
#define XENSIV_BGT60TRXX_CONF_IMPL
#include "radar_settings_tr13c.h"
#include "telemetry.h"
#include "radar_module.h"

#define DEBUG_RADAR 0
#define DEBUG_PLOT 0
#define DEBUG_LED 1
#define RADAR_CB_RATE 1000  // ms

/*******************************************************************************
 * Macro Settings
 ******************************************************************************/
#define XENSIV_BGT60TRXX_SPI_FREQUENCY      (20000000UL)
#define NUM_SAMPLES_PER_FRAME               (XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP *\
                                             XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME  *\
                                             XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS)
#define NUM_CHIRPS_PER_FRAME                XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME
#define NUM_SAMPLES_PER_CHIRP               XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP
#define RADAR_TASK_NAME                     "radar_task"
#define RADAR_TASK_STACK_SIZE               (configMINIMAL_STACK_SIZE * 4)
#define RADAR_TASK_PRIORITY                 (configMAX_PRIORITIES - 1)
#define PROCESSING_TASK_NAME                "processing_task"
#define PROCESSING_TASK_STACK_SIZE          (configMINIMAL_STACK_SIZE * 4)

#define PROCESSING_TASK_PRIORITY            (configMAX_PRIORITIES - 2)
#define CLI_TASK_NAME                       "cli_task"
#define CLI_TASK_STACK_SIZE                 (configMINIMAL_STACK_SIZE * 10)
#define CLI_TASK_PRIORITY                   (tskIDLE_PRIORITY)


/*******************************************************************************
 * Global State 
 ******************************************************************************/


#define MICRO_PLOT_VALUE 0.5f
#define MACRO_PLOT_VALUE 1.5f
#define MICRO_IF_MACRO_PLOT_VALUE 1.0f
#define ABSENCE_PLOT_VALUE -0.05f

static radar_data_payload_t radar_data_4_db = {0};

static uint32_t seq = 0;

static spi_device_handle_t    spi_obj;
static xensiv_bgt60trxx_esp_t bgt60_obj;

static DMA_ATTR uint16_t bgt60_buffer[NUM_SAMPLES_PER_FRAME];

static bgt60_presence_handle_t presence_handle;


TaskHandle_t radar_task_handler = NULL;
TaskHandle_t processing_task_handler = NULL;

static int32_t init_leds(void);
static int32_t init_sensor(void);

static void xensiv_bgt60trxx_interrupt_handler(void *arg);

/**
 * @brief make data ready for enqueuing
 */
static void set_radar_data_4_db(const bgt60_presence_event_t *event);


/**
 * @brief make data ready for enqueuing
 */
static void presence_detection_cb(bgt60_presence_handle_t       handle,
                            const bgt60_presence_event_t *event,
                            void                         *data);



static void xensiv_bgt60trxx_interrupt_handler(void *arg)
{
    (void)arg;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(radar_task_handler, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}


static void set_radar_data_4_db(const bgt60_presence_event_t *event)
{
    radar_data_4_db.micro_energy = event->micro_energy;
    radar_data_4_db.macro_energy = event->macro_energy;
    radar_data_4_db.bin_index = event->range_bin;
    radar_data_4_db.distance_m = event->range_m;
    radar_data_4_db.presence_estimation = event->state;
}


/* Update the cached database payload and drive the indicator LED. */
static void presence_detection_cb(bgt60_presence_handle_t       handle,
                            const bgt60_presence_event_t *event,
                            void                         *data)
{
    (void)handle;
    (void)data;

    /* Limit debug output to one print per second. */
    static uint32_t last_print_ms = 0;
    const uint32_t  now_ms        = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if ((now_ms - last_print_ms) < RADAR_CB_RATE) return;
    last_print_ms = now_ms;

    seq++;
    set_radar_data_4_db(event);
    telemetry_enqueue(TELEMETRY_SOURCE_RADAR, seq, &radar_data_4_db, sizeof(radar_data_4_db));



    #if DEBUG_RADAR
    ESP_LOGI("INFO", "Presence: %s (Macro | Bin %" PRIi32 " | %.2f m"
            " | macro_e=%.4f | micro_e=%.4f | t=%" PRIu32 " ms)\r\n",
            event->state == BGT60_PRESENCE_STATE_ABSENCE ? "ABSENCE" : "PRESENT",
            event->range_bin, event->range_m,
            event->macro_energy, event->micro_energy,
            event->timestamp);
    #endif

    #if DEBUG_PLOT
    
    if (event->state == BGT60_PRESENCE_STATE_ABSENCE) {
        printf("%f, %.4f, %.4f\n",
            ABSENCE_PLOT_VALUE,
            event->micro_energy,
            event->macro_energy);
    } else if (event->state == BGT60_PRESENCE_STATE_MACRO) {
        printf("%f, %.4f, %.4f\n",
            MACRO_PLOT_VALUE,
            event->micro_energy,
            event->macro_energy);
    } else if (event->state == BGT60_PRESENCE_STATE_MICRO) {
        printf("%f, %.4f, %.4f\n",
            MICRO_PLOT_VALUE,
            event->micro_energy,
            event->macro_energy);
    } else if (event->state == BGT60_PRESENCE_STATE_MACRO_IF_MICRO) {
        printf("%f, %.4f, %.4f\n",
            MICRO_IF_MACRO_PLOT_VALUE,
            event->micro_energy,
            event->macro_energy);
    }
/*
    printf("%d, %.4f, %.4f\n",
            event->state,
            event->micro_energy, 
            event->macro_energy);
    
*/
#endif 
     #if DEBUG_LED
            bool led_on = (event->state != BGT60_PRESENCE_STATE_ABSENCE);
            gpio_set_level(PIN_LED_WHITE, led_on);
    #endif 
}

/*******************************************************************************
 * init_sensor
 *
 * Configure the SPI bus, initialize the radar device, and register the IRQ.
 ******************************************************************************/
static int32_t init_sensor(void)
{
    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = PIN_XENSIV_BGT60TRXX_SPI_MOSI,
        .miso_io_num     = PIN_XENSIV_BGT60TRXX_SPI_MISO,
        .sclk_io_num     = PIN_XENSIV_BGT60TRXX_SPI_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = NUM_SAMPLES_PER_FRAME * 2
    };

    esp_err_t err = spi_bus_initialize(SPI3_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        bus_diag_spi_error(err, "spi_bus_initialize");
        printf("ERROR: spi_bus_initialize failed\n");
        return -1;
    }

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = XENSIV_BGT60TRXX_SPI_FREQUENCY,
        .mode           = 0,
        .spics_io_num   = PIN_XENSIV_BGT60TRXX_SPI_CSN,
        .queue_size     = 1,
        .pre_cb         = NULL,
        .post_cb        = NULL
    };

    err = spi_bus_add_device(SPI3_HOST, &dev_cfg, &spi_obj);
    if (err != ESP_OK) {
        bus_diag_spi_error(err, "spi_bus_add_device");
        printf("ERROR: spi_bus_add_device failed\n");
        return -1;
    }

    err = xensiv_bgt60trxx_esp_init(&bgt60_obj,
                                  spi_obj,
                                  PIN_XENSIV_BGT60TRXX_SPI_CSN,
                                  PIN_XENSIV_BGT60TRXX_RSTN,
                                  true,
                                  register_list,
                                  XENSIV_BGT60TRXX_CONF_NUM_REGS);
    if (err != ESP_OK) {
        bus_diag_spi_error(err, "xensiv_bgt60trxx_esp_init");
        printf("ERROR: xensiv_bgt60trxx_esp_init failed\n");
        return -1;
    }

    err = xensiv_bgt60trxx_esp_interrupt_init(&bgt60_obj,
                                            NUM_SAMPLES_PER_FRAME,
                                            PIN_XENSIV_BGT60TRXX_IRQ,
                                            xensiv_bgt60trxx_interrupt_handler,
                                            NULL);
    if (err != ESP_OK) {
        bus_diag_spi_error(err, "xensiv_bgt60trxx_esp_interrupt_init");
        printf("ERROR: xensiv_bgt60trxx_esp_interrupt_init failed\n");
        return -1;
    }

    return 0;
}
/*******************************************************************************
 * init_leds
 *
 * Configure the status LED used by the radar presence state machine.
 ******************************************************************************/
static int32_t init_leds(void)
{
    gpio_config_t led_conf = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_DEF_OUTPUT,
        .pin_bit_mask = (1ULL << PIN_LED_WHITE),
        .pull_down_en = 0,
        .pull_up_en   = 1
    };

    if (gpio_config(&led_conf) != ESP_OK) return -1;
    gpio_set_level(PIN_LED_WHITE, 0);
    return 0;
}



/*******************************************************************************
 * radar_init_start_task
 *
 * Initialize the radar hardware and wait for frame-ready notifications.
 ******************************************************************************/
void radar_init_start_task(void *pvParameters)
{
    (void)pvParameters;
    // TODO: Clean error handling, not that (ESP_OK, ESP_FAIL,... and no prints, use LOGE)
    if (init_sensor() != 0) ESP_ERROR_CHECK(ESP_FAIL);
    if (init_leds()   != 0) ESP_ERROR_CHECK(ESP_FAIL);

    if (xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true) != XENSIV_BGT60TRXX_STATUS_OK)
        ESP_ERROR_CHECK(ESP_FAIL);

    for (;;)
    {

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (xensiv_bgt60trxx_get_fifo_data(&bgt60_obj.dev,
                                           bgt60_buffer,
                                           NUM_SAMPLES_PER_FRAME) == XENSIV_BGT60TRXX_STATUS_OK)
        {
            if (processing_task_handler != NULL) {
                xTaskNotifyGive(processing_task_handler);
            }
        }
        else
        {
            bus_diag_spi_error(ESP_FAIL, "xensiv_bgt60trxx_get_fifo_data");
            printf("Error receiving fifo data\n");
        }
    }
}

/*******************************************************************************
 * radar_processing_task
 *
 * Allocate the presence detector, print the selected configuration, and feed
 * the incoming frames into the processing pipeline.
 ******************************************************************************/
void radar_processing_task(void *pvParameters)
{
    (void)pvParameters;

    static const bgt60_presence_config_t default_config = {
        .f_start_hz                = (float)XENSIV_BGT60TRXX_CONF_START_FREQ_HZ,
        .f_end_hz                  = (float)XENSIV_BGT60TRXX_CONF_END_FREQ_HZ,

        .max_range_m               = 3.0f,
        .min_range_bin             = 1,

        .macro_threshold           = 2.f,
        .macro_hold_time_ms        = 1000,

        .tau_slow_s                = 1.f,
        .tau_fast_s                = 0.1f,

        .micro_threshold           = 0.04f,
        .micro_hold_time_ms        = 3000,
        .micro_confirm_frames      = 3,
        .tau_breath_low_s          = 2.0f,
        .tau_breath_high_s         = 0.4f,

        .macro_if_micro_timeout_ms = 3000,

        .num_samples_per_chirp     = NUM_SAMPLES_PER_CHIRP,
        .num_chirps_per_frame      = NUM_CHIRPS_PER_FRAME,
        .frame_rate_hz             = (1.0f / XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S), /* ~200 Hz */
    };

    if (bgt60_presence_alloc(&presence_handle, &default_config,
                             pvPortMalloc, vPortFree) != BGT60_PRESENCE_OK)
        ESP_ERROR_CHECK(ESP_FAIL);
    #ifdef OFF
    printf("\r\n--------------------------------------------\r\n");
    printf("  BGT60TR13C radar configuration\r\n");
    printf("--------------------------------------------\r\n");
    printf("  Start frequency  : %.1f GHz\r\n",  default_config.f_start_hz / 1e9f);
    printf("  Stop frequency   : %.1f GHz\r\n",  default_config.f_end_hz   / 1e9f);
    printf("  Bin length       : %.3f m\r\n",    bgt60_presence_get_bin_length(presence_handle));
    printf("  Range            : %.2f m\r\n",    default_config.max_range_m);
    printf("  Min range bin    : %u\r\n",         default_config.min_range_bin);
    printf("  Macro threshold  : %.2f\r\n",       default_config.macro_threshold);
    printf("  Macro hold time  : %" PRIu32 " ms\r\n", default_config.macro_hold_time_ms);
    printf("  tau_slow         : %.1f s\r\n",     default_config.tau_slow_s);
    printf("  tau_fast         : %.2f s\r\n",     default_config.tau_fast_s);
    printf("  Micro threshold   : %.2f\r\n",       default_config.micro_threshold);
    printf("  Micro hold time   : %" PRIu32 " ms\r\n", default_config.micro_hold_time_ms);
    printf("  tau_breath_low   : %.1f s  (~%.2f Hz)\r\n",
           default_config.tau_breath_low_s,
           1.0f / (2.0f * 3.14159f * default_config.tau_breath_low_s));
    printf("  tau_breath_high  : %.1f s  (~%.2f Hz)\r\n",
           default_config.tau_breath_high_s,
           1.0f / (2.0f * 3.14159f * default_config.tau_breath_high_s));
    printf("  Frame rate       : %.1f Hz\r\n",    default_config.frame_rate_hz);
    printf("  Samples/chirp    : %u\r\n",         default_config.num_samples_per_chirp);
    printf("  Chirps/frame     : %u\r\n",         default_config.num_chirps_per_frame);
    printf("--------------------------------------------\r\n\r\n");
    #endif
    
    bgt60_presence_set_callback(presence_handle, presence_detection_cb, NULL);
    
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        bgt60_presence_process_frame(presence_handle,
                                     bgt60_buffer,
                                     NUM_SAMPLES_PER_FRAME,
                                     telemetry_now_ms());
    }
}
