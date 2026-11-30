file(GLOB vendor_srcs "vendor/*.c" "vendor/lib/*.c")

idf_component_register(
    SRCS    "platform/platform.c"
            "source/vd6283_module.c"
            ${vendor_srcs}
    # platform/ must come before vendor/ so our platform.h shadows ST's template.
    # Both are PRIV_INCLUDE_DIRS (not public): vd6283_module.h, the only public
    # header, doesn't need them, and leaking "platform" publicly collides with
    # sensor-vl53l8cx's own "platform" dir (both vendor a file named platform.h).
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "platform" "vendor" "vendor/lib"
    REQUIRES "driver" "freertos" "esp_common" "log" "esp_driver_i2c" "esp_driver_gpio" "esp_driver_spi"
)
