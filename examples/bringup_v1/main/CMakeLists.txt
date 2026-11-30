idf_component_register(SRCS "main.c" "vl53l9_platform.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_i2c esp_driver_gpio esp_driver_ledc esp_driver_pcnt)
