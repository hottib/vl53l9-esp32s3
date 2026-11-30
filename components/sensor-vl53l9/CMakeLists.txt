idf_component_register(
    SRCS    "source/vl53l9_module.c"
            "vendor/vl53l9.c"
    INCLUDE_DIRS "include"
    # ST core headers stay private: the application only sees vl53l9_module.h
    PRIV_INCLUDE_DIRS "vendor"
    REQUIRES "esp_driver_i2c" "esp_driver_gpio" "freertos"
    PRIV_REQUIRES "esp_driver_ledc" "log" "esp_rom"
)
