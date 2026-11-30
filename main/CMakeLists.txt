# CONFIG_LUMI_TOF_STANDALONE_TEST builds the standalone ToF test instead of the app
if(CONFIG_LUMI_TOF_STANDALONE_TEST)
    set(app_src toftest.c)
else()
    set(app_src main.c)
endif()

idf_component_register(SRCS ${app_src}
                       REQUIRES sensor-bme690
                                sensor-bmp580
                                sensor-vl53l8cx
                                sensor-vl53l9
                                sensor-vd6283
                                sensor-dsp
                                sensor-lsm6dsox
                                floor-predictor
                                light-sensor
                                lumi_radar
                                lumi_bsp
                                esp_event
                                esp_driver_gpio
                                esp_driver_i2c
                                esp_driver_ledc
                                esp_driver_uart
                                telemetry
                                nvs_flash
                                lumi_mqtt
                                lumi_wifi
                                lumi_health
                                lumi_ota
                         )    
