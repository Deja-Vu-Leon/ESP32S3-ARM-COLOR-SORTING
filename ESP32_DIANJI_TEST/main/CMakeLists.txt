idf_component_register(SRCS "external_comms.c" "espnow_slave.c" "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_driver_gpio esp_driver_uart esp_rom freertos console nvs_flash esp_wifi esp_event esp_netif)
