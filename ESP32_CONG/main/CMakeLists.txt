idf_component_register(SRCS "ultrasonic.c" "servo.c" "oled_display.c" "external_comms.c" "espnow_slave.c" "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_driver_gpio esp_driver_uart esp_driver_i2c esp_driver_ledc esp_rom esp_timer freertos console nvs_flash esp_wifi esp_event esp_netif)
