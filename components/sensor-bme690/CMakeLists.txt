idf_component_register(
    SRCS    "platform/platform.c"
            "source/bme690_module.c"
            "vendor/BME690_SensorAPI/bme69x.c"
    INCLUDE_DIRS      "include"
    PRIV_INCLUDE_DIRS "platform"
                      "vendor/BME690_SensorAPI"
    REQUIRES "driver" "freertos" "esp_common" "log" "esp_driver_i2c" "esp_driver_gpio" "esp_driver_spi"
)
