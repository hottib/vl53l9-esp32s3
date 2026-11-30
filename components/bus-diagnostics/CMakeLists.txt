idf_component_register(
    SRCS bus_diagnostics.c
    INCLUDE_DIRS "include"
    REQUIRES "telemetry" "freertos"
    PRIV_REQUIRES "log" "esp_timer"
)
