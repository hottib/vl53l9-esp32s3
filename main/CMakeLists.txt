idf_component_register(SRCS "main.c" "steval_hal.c" "st_platform_glue.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES vl53l9_core esp_driver_i2c esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_timer)
