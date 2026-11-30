idf_component_register(
    SRCS light_sensor_module.c
    INCLUDE_DIRS "include"
    REQUIRES "sensor-vd6283"
             "telemetry"
             "lumi_bsp"
             "bus-diagnostics"
             "esp_timer"
             "freertos"
    PRIV_REQUIRES "log"
)
