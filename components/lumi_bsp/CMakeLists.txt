idf_component_register(
    SRCS "src/bsp_compat.c"
         "src/bsp_i2c.c"
    INCLUDE_DIRS "include"
    REQUIRES "driver"
    PRIV_REQUIRES "esp_app_format"
)

