idf_component_register( SRCS "lumi_ota.c"
                        INCLUDE_DIRS "include"
                        REQUIRES lumi_wifi esp_event log nvs_flash app_update esp_https_ota esp_http_client json mbedtls
)