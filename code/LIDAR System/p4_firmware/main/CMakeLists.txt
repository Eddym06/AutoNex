set(WRO_CORE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../main")

# Rama Prueba-1: solo LiDAR, servo SCS0009 y driver del motor DRV8871.
idf_component_register(
    SRCS
        "app_main.c"
        "hw_motors.c"
        "hw_steering.c"
        "scs_protocol.c"
        "hw_lidar.c"
    INCLUDE_DIRS
        "."
        "${WRO_CORE_DIR}"
    REQUIRES driver esp_timer nvs_flash esp_driver_gpio esp_driver_ledc
)
