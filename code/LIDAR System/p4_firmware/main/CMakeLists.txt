set(WRO_CORE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../main")
set(WRO_ORCHESTRATOR_DIR "${CMAKE_CURRENT_LIST_DIR}/../../orchestrator")
set(WRO_SHARED_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../shared")

# Rama Prueba-1: LiDAR, servo SCS0009, DRV8871, encoder y telemetria $T/$L
# para la pagina (radar/mapa, encoder y botones de motor por Web Serial).
idf_component_register(
    SRCS
        "app_main.c"
        "hw_motors.c"
        "hw_steering.c"
        "scs_protocol.c"
        "hw_lidar.c"
        "hw_encoders.c"
        "hw_imu.c"
    INCLUDE_DIRS
        "."
        "${WRO_CORE_DIR}"
        "${WRO_ORCHESTRATOR_DIR}"
        "${WRO_SHARED_DIR}"
    REQUIRES driver esp_timer nvs_flash esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_driver_i2c
)
