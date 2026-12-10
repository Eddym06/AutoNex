set(WRO_CORE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../main")
set(WRO_ORCHESTRATOR_DIR "${CMAKE_CURRENT_LIST_DIR}/../../orchestrator")
set(WRO_SHARED_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../shared")

# Logica del robot sin hardware (la misma que corre en el simulador).
file(GLOB WRO_CORE_SRC "${WRO_CORE_DIR}/*.c")

# Banco de rendimiento (CONFIG_WRO_PERF_BENCH): mide con datos sinteticos y no arranca el control normal.
set(WRO_PERF_SRC "")
if(CONFIG_WRO_PERF_BENCH)
    list(APPEND WRO_PERF_SRC "perf_bench.c")
endif()

# Rama Prueba-1: LiDAR, servo SCS0009, DRV8871, encoder, IMU, ToF y telemetria $T/$L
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
        "hw_tof.c"
        "hw_camera.c"        "hw_espnow.c"
        "remote_link.c"
        ${WRO_PERF_SRC}
        ${WRO_CORE_SRC}
        "${WRO_ORCHESTRATOR_DIR}/p4_runtime.c"
        "${WRO_ORCHESTRATOR_DIR}/wro_controller.c"
        "${WRO_ORCHESTRATOR_DIR}/lap_mission.c"
        "${WRO_SHARED_DIR}/config_fields.c"
        "${WRO_SHARED_DIR}/sensor_table_protocol.c"
    INCLUDE_DIRS
        "."
        "${WRO_CORE_DIR}"
        "${WRO_ORCHESTRATOR_DIR}"
        "${WRO_SHARED_DIR}"
    REQUIRES driver esp_timer nvs_flash esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_driver_i2c
             esp_wifi esp_netif esp_event esp_http_client mbedtls app_update espcoredump
)

# Camino caliente del robot: mas optimizado (sin -ffinite-math-only: el codigo valida con isfinite).
foreach(hot it_plan local_obstacle_map arena_localizer odometry)
    set_source_files_properties("${WRO_CORE_DIR}/${hot}.c" PROPERTIES COMPILE_OPTIONS "-O3;-fno-math-errno;-fno-trapping-math")
endforeach()

# Clave del enlace remoto: archivo fuera de git (el repo es publico); lo crea remoto/servidor.py.
set(WRO_KEY_FILE "${CMAKE_CURRENT_LIST_DIR}/../clave_remota.txt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${WRO_KEY_FILE}")
if(EXISTS "${WRO_KEY_FILE}")
    file(STRINGS "${WRO_KEY_FILE}" WRO_KEY LIMIT_COUNT 1)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE "WRO_REMOTE_KEY=\"${WRO_KEY}\"")
else()
    message(WARNING "Falta clave_remota.txt: el firmware se compila SIN enlace remoto")
endif()
