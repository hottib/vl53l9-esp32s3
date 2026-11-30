file(GLOB vendor_srcs "vendor/*.c")

idf_component_register(
    SRCS    "platform/platform.c"
            "source/vl53l8cx_module.c"
            ${vendor_srcs}
    # platform/ must come before vendor/ so our platform.h shadows ST's template
    INCLUDE_DIRS "include" "platform" "vendor"
    REQUIRES "driver" "freertos" "esp_common" "log" "esp_driver_i2c" "esp_driver_gpio"
)
