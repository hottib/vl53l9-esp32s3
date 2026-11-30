idf_component_register(
    SRCS "lsm6dsox.c" "src/lsm6dsox_reg.c"
    INCLUDE_DIRS "." "include" "src"
    REQUIRES driver "esp_driver_i2c" "esp_driver_gpio" "esp_driver_spi"
)

include(package_manager)
cu_pkg_define_version(${CMAKE_CURRENT_LIST_DIR})