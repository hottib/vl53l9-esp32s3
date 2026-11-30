set(srcs "source/bmp580_module.c")
set(incs "include")

if(CONFIG_SENSOR_BMP580_EXAMPLE)
    list(APPEND srcs "examples/bmp580_example.c")
    list(APPEND incs "examples")
endif()

idf_component_register(
    SRCS              ${srcs}
    INCLUDE_DIRS      ${incs}
    PRIV_INCLUDE_DIRS "source"
    REQUIRES          "esp_driver_i2c" "esp_driver_gpio" "esp_common"
    PRIV_REQUIRES     "freertos" "log" "esp_timer"
)
