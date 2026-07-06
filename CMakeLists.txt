idf_component_register(SRCS "hmc8553L.c" "mpu6050.c" "main.c" "mqttwifi.c" "dprocess.c"
                            "mahony/mahony_main.c" "mahony/mahony.c"
                            "drv/flash_storage.c"  "drv/gpio_led.c" "drv/uart_input.c"
                            "cal/accel_cal.c" "cal/gyro_cal.c" "cal/gyro_integration.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_wifi mqtt nvs_flash esp_event cjson driver 
                       esp_driver_gpio esp_timer esp_driver_uart)