idf_component_register( SRCS health_task.c
                        INCLUDE_DIRS include
                        REQUIRES lumi_wifi lumi_mqtt nvs_flash bus-diagnostics
                        PRIV_REQUIRES esp_app_format
                        )