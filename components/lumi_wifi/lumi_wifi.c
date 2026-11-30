/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <string.h>

#include "esp_err.h"
#include "esp_netif_ip_addr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "portmacro.h"
#include "sdkconfig.h"

#include "lumi_wifi.h"


static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0 	// Bit for a successful connection
#define WIFI_FAIL_BIT 		BIT1	// NOT USED - Bit for too many retries without establishing a connection 

static const char *TAG = "lumi_wifi";
static volatile bool s_wifi_connected;
static volatile uint32_t s_wifi_reconnect_count;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg;

	if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
		esp_wifi_connect();
	}

	if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
		s_wifi_connected = false;
		s_wifi_reconnect_count++;
		ESP_LOGW(TAG, "WiFi disconnected, reconnecting");
		esp_wifi_connect();
	}

	if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
		s_wifi_connected = true;
		ip_event_got_ip_t* event = (ip_event_got_ip_t*) data;
		ESP_LOGI(TAG, "Acquired IP: %d.%d.%d.%d", IP2STR(&event->ip_info.ip));
		xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
	}
}

esp_err_t lumi_wifi_init_sta(void)
{
	s_wifi_event_group = xEventGroupCreate();

	esp_err_t err = esp_netif_init();
	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
		return err;
	}

	esp_netif_create_default_wifi_sta();

	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&cfg));

	ESP_ERROR_CHECK(esp_event_handler_register(	WIFI_EVENT,
												ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
	ESP_ERROR_CHECK(esp_event_handler_register(	IP_EVENT,
												IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

	wifi_config_t wifi_cfg = {
		.sta = {
			.ssid = CONFIG_LUMI_WIFI_SSID,
			.password = CONFIG_LUMI_WIFI_PASSWORD,
			.threshold.authmode = CONFIG_LUMI_WIFI_SCAN_AUTH_MODE_THRESHOLD,
			.sae_pwe_h2e = CONFIG_LUMI_WIFI_SAE_MODE,
			.sae_h2e_identifier = CONFIG_LUMI_WIFI_PW_ID,
		},
	};

	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
	ESP_ERROR_CHECK(esp_wifi_start());

	EventBits_t bits = xEventGroupWaitBits(	s_wifi_event_group,
											WIFI_CONNECTED_BIT |WIFI_FAIL_BIT,
											pdFALSE,
											pdFALSE,
											portMAX_DELAY);

	if (bits & WIFI_CONNECTED_BIT){
		ESP_LOGI(TAG, "Connected to AP SSID: %s", CONFIG_LUMI_WIFI_SSID);
		return ESP_OK;
	} else if (bits & WIFI_FAIL_BIT) {
		ESP_LOGE(TAG, "Failed to connect to AP SSID: %s", CONFIG_LUMI_WIFI_SSID);
		return ESP_FAIL;
	} else {
		ESP_LOGE(TAG, "Unexpected Event.");
		return ESP_ERR_INVALID_STATE;
	}
}

bool lumi_wifi_is_connected(void)
{
	return s_wifi_connected;
}

int8_t lumi_wifi_get_rssi(void)
{
	wifi_ap_record_t ap_info;
	if (!s_wifi_connected) {
		return -127;
	}
	esp_err_t err = esp_wifi_sta_get_ap_info(&ap_info);
	if ( err != ESP_OK) {
		ESP_LOGD(TAG, "Failed to get AP information (%s)", esp_err_to_name(err));
		return -127;
	}

	return ap_info.rssi;
}

uint32_t lumi_wifi_get_reconnect_count(void)
{
	return s_wifi_reconnect_count;
}

