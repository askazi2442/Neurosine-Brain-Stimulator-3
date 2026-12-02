idf_component_register(SRCS "main.c" "fsm.c" "oled_driver.c" "system_model.c"
                            "i2c_dds_master.c" "gpio_helpers.c" "adc_voltage.c" "battery_monitor.c"
                    INCLUDE_DIRS "."
                    REQUIRES bt nvs_flash log esp_common freertos
                              esp_driver_i2c esp_driver_gpio esp_adc esp_pm)