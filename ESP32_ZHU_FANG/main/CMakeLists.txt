idf_component_register(
    SRCS
        "main.c"
        "robot_motion.c"
        "robot_positions.c"
        "pose_storage.c"
        "espnow_master.c"
        "ble_console.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio console nvs_flash esp_wifi esp_event esp_netif bt
)
