idf_component_register(
    SRCS "src/radar_module.c"
    INCLUDE_DIRS "include"
    # radar_module.h only needs freertos + telemetry publicly; the BGT60TRxx
    # driver, presence algorithm, GPIO map, bus diagnostics, and SPI/timer
    # APIs are all implementation details of radar_module.c.
    REQUIRES "telemetry" "freertos"
    PRIV_REQUIRES "sensor-xensiv-bgt60trxx"
                  "lumi_presence"
                  "lumi_bsp"
                  "bus-diagnostics"
                  "driver"
                  "esp_timer"
                  "log"
)
