/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <stdio.h>
#include "esp_err.h"
#include "esp_ota_ops.h"
#include "esp_event.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_http_client.h"
#include "freertos/projdefs.h"
#include "sdkconfig.h"
#include "esp_crt_bundle.h"

typedef struct
{
    int major;
    int minor;
    int patch;
} lumi_version_t;

static const char *TAG = "Lumi OTA";

static esp_http_client_config_t config;
static esp_https_ota_config_t ota_config;
esp_https_ota_handle_t https_ota_handle = NULL;

static bool compare_versions(const char* old_v, const char* new_v);
static void ota_wait_for_update_task(void *arg);
static esp_err_t perform_ota();
static esp_err_t _http_client_init_cb(esp_http_client_handle_t http_client);
static esp_err_t validate_image_header(esp_app_desc_t *new_app_info);
static esp_err_t version_from_string(const char *string, lumi_version_t *out);

static void event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == ESP_HTTPS_OTA_EVENT)
    {
        switch (event_id)
        {
        case ESP_HTTPS_OTA_START:
            ESP_LOGD(TAG, "Starting OTA update");
            break;
        case ESP_HTTPS_OTA_CONNECTED:
            ESP_LOGD(TAG, "Connected to server");
            break;
        case ESP_HTTPS_OTA_GET_IMG_DESC:
            ESP_LOGD(TAG, "Reading Image Description");
            break;
        case ESP_HTTPS_OTA_VERIFY_CHIP_ID:
            ESP_LOGD(TAG, "Verifying chip id of new image: %d", *(esp_chip_id_t *)event_data);
            break;
        case ESP_HTTPS_OTA_VERIFY_CHIP_REVISION:
            ESP_LOGD(TAG, "Verifying chip revision of new image: %d", *(esp_chip_id_t *)event_data);
            break;
        case ESP_HTTPS_OTA_DECRYPT_CB:
            ESP_LOGD(TAG, "Callback to decrypt function");
            break;
        case ESP_HTTPS_OTA_WRITE_FLASH:
            ESP_LOGD(TAG, "Writing to flash: %d written", *(int *)event_data);
            break;
        case ESP_HTTPS_OTA_UPDATE_BOOT_PARTITION:
            ESP_LOGD(TAG, "Boot partition updated. Next Partition: %d", *(esp_partition_subtype_t *)event_data);
            break;
        case ESP_HTTPS_OTA_FINISH:
            ESP_LOGI(TAG, "OTA finish");
            break;
        case ESP_HTTPS_OTA_ABORT:
            ESP_LOGD(TAG, "OTA abort");
            break;
        }
    }
}

esp_err_t lumi_ota_init()
{
    ESP_LOGI(TAG, "Initializing lumi_ota!");

    ESP_ERROR_CHECK(esp_event_handler_register(
        ESP_HTTPS_OTA_EVENT,
        ESP_EVENT_ANY_ID,
        &event_handler,
        NULL
    ));

    // config ota connection
    config.timeout_ms = CONFIG_LUMI_OTA_RECV_TIMEOUT;
    config.keep_alive_enable = true;
    config.buffer_size = CONFIG_LUMI_OTA_BUF_SIZE;
    config.crt_bundle_attach = esp_crt_bundle_attach;
#ifdef CONFIG_LUMI_SKIP_COMMON_NAME_CHECK
    config.skip_cert_common_name_check = true;
#endif

    ota_config.http_client_init_cb = _http_client_init_cb;

    BaseType_t err = xTaskCreate(
        ota_wait_for_update_task,
        "ota_wait",
        1024 * 8,
        NULL,
        2,
        NULL
    );

    if (err != pdPASS)
    {
        ESP_LOGE(TAG, "Couldn't start OTA task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

static void ota_wait_for_update_task(void *arg)
{
    while(1){
        // Logic of waiting for mqtt message
        

        // adding url to config
        const char* update_url = NULL;
        config.url = update_url;

        // finish config
        ota_config.http_config = &config;

        esp_err_t err = perform_ota();
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to perform OTA update, wait for next MQTT ota message.");
        }
    }
}

static esp_err_t perform_ota()
{
    ESP_LOGI(TAG, "Starting OTA update.");

    esp_err_t err = ESP_OK;

    // establish ota connection
    err = esp_https_ota_begin(&ota_config, &https_ota_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ESP HTTPS OTA Begin failed");
        return ESP_FAIL;
    }

    // get description
    esp_app_desc_t app_desc = {};
    err = esp_https_ota_get_img_desc(https_ota_handle, &app_desc);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to get image description");
        esp_https_ota_abort(https_ota_handle);
        return ESP_FAIL;
    }

    // verify image header
    err = validate_image_header(&app_desc);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "image header verification failed");
        esp_https_ota_abort(https_ota_handle);
        return ESP_FAIL;
    }

    // downloads image
    while (1)
    {
        err = esp_https_ota_perform(https_ota_handle);
        if (err != ESP_ERR_HTTPS_OTA_IN_PROGRESS)
        {
            break;
        }

        const size_t len = esp_https_ota_get_image_len_read(https_ota_handle);
        ESP_LOGD(TAG, "Image bytes read: %d", len);
    }

    // check if image complete
    if (esp_https_ota_is_complete_data_received(https_ota_handle) != true)
    {
        ESP_LOGE(TAG, "Complete data was not received.");
        esp_https_ota_abort(https_ota_handle);
        return ESP_FAIL;
    }
    else
    {
        esp_err_t ota_finish_err = esp_https_ota_finish(https_ota_handle);
        if ((err == ESP_OK) && (ota_finish_err == ESP_OK))
        {
            ESP_LOGI(TAG, "OTA upgrade successful. Rebooting ...");
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            esp_restart();
            vTaskDelete(NULL);
        }
        else {
        {
            ESP_LOGE(TAG, "OTA upgrade failed: %s", esp_err_to_name(ota_finish_err));
            return ESP_FAIL;
        }
        }
    }
}

/**
This callback is called before the OTA starts, can be custom configured. Only gives back an ESP_OK in default.
*/
static esp_err_t _http_client_init_cb(esp_http_client_handle_t http_client)
{
    esp_err_t err = ESP_OK;
    /* Uncomment to add custom headers to HTTP request */
    // err = esp_http_client_set_header(http_client, "Custom-Header", "Value");
    return err;
}

/**
Makes sure the image header is there and readable. OTA can be configured to skip the version check.
*/
static esp_err_t validate_image_header(esp_app_desc_t *new_app_info)
{
    if (new_app_info == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_app_desc_t running_app_info;
    if (esp_ota_get_partition_description(running, &running_app_info) == ESP_OK)
    {
        ESP_LOGI(TAG, "Running firmware version: %s", running_app_info.version);
        ESP_LOGI(TAG, "Server firmware version: %s", new_app_info->version);
    }

#ifndef CONFIG_LUMI_SKIP_VERSION_CHECK
    if (!compare_versions(running_app_info.version, new_app_info->version))
    {
        ESP_LOGI(TAG, "Server version is not later than current version. OTA is not performed.");
        return ESP_FAIL;
    }
#endif

    return ESP_OK;
}

/*Compares the new and current version and return true if a update can be made, otherwise false.*/
static bool compare_versions(const char *old, const char *new)
{
    lumi_version_t current_version, new_version;

    if (!version_from_string(old, &current_version))
    {
        ESP_LOGE(TAG, "Problem with extracting the current firmware version! See prior logs for information.");
    }
    if (!version_from_string(new, &new_version))
    {
        ESP_LOGE(TAG, "Problem with extracting the server firmware version! See prior logs for information.");
    }

    if (current_version.major != new_version.major)
    {
        return current_version.major < new_version.major;
    }
    else if (current_version.minor != new_version.minor)
    {
        return current_version.minor < new_version.minor;
    }
    else if (current_version.patch != new_version.patch)
    {
        return current_version.patch < new_version.patch;
    }
    else
    {
        return 0;
    }
}

/*Converts the version from a string to a struct of ints so logic can be applied.*/
static esp_err_t version_from_string(const char *string, lumi_version_t *out)
{
    char major_str[4], minor_str[4], patch_str[4];
    ESP_LOGD(TAG, "Used string to get version: %s", string);

    // getting the major version
    int i = 0;
    int pos = 0;
    while (true)
    {
        if (string[pos] == '.' || string[pos] == '\0')
            break;
        if (i >= sizeof(major_str) - 1)
        {
            ESP_LOGE(TAG, "Major versions exceeds the %d digit limit!", sizeof(major_str) - 1);
            return ESP_FAIL;
        }

        major_str[i] = string[pos];
        i++;
        pos++;
    }
    major_str[i] = '\0';

    // getting the minor version
    i = 0;
    pos++;
    while (true)
    {
        if (string[pos] == '.' || string[pos] == '\0')
            break;
        if (i >= sizeof(minor_str) - 1)
        {
            ESP_LOGE(TAG, "Minor versions exceeds the %d digit limit!", sizeof(minor_str) - 1);
            return ESP_FAIL;
        }

        minor_str[i] = string[pos];
        i++;
        pos++;
    }
    minor_str[i] = '\0';

    // getting the patch version
    i = 0;
    pos++;
    while (true)
    {
        if (string[pos] == '.' || string[pos] == '\0')
            break;
        if (i >= sizeof(patch_str) - 1)
        {
            ESP_LOGE(TAG, "Patch versions exceeds the %d digit limit!", sizeof(patch_str) - 1);
            return ESP_FAIL;
        }

        patch_str[i] = string[pos];
        i++;
        pos++;
    }
    patch_str[i] = '\0';

    // getting the integer values
    sscanf(major_str, "%d", &out->major);
    sscanf(minor_str, "%d", &out->minor);
    sscanf(patch_str, "%d", &out->patch);

    return ESP_OK;
}