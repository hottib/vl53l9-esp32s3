idf_component_register(SRCS "xensiv_bgt60trxx.c" "xensiv_bgt60trxx_esp.c"
                    INCLUDE_DIRS "."
                    REQUIRES "driver" "freertos" "esp_driver_i2c" "esp_driver_gpio" "esp_driver_spi")