set(WRO_HW_DIR   "${CMAKE_CURRENT_LIST_DIR}/../../p4_firmware/main")
set(WRO_CORE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../main")
set(WRO_ORCHESTRATOR_DIR "${CMAKE_CURRENT_LIST_DIR}/../../orchestrator")
set(WRO_SHARED_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../shared")

# El Kconfig es UNO solo (el del P4, junto a los drivers). Se copia aqui al configurar para no
# tener dos listas de pines que se desincronicen; los valores del S3 van en sdkconfig.defaults.
configure_file("${WRO_HW_DIR}/Kconfig.projbuild" "${CMAKE_CURRENT_LIST_DIR}/Kconfig.projbuild" COPYONLY)

# Logica del robot sin hardware (la misma que corre en el simulador).
file(GLOB WRO_CORE_SRC "${WRO_CORE_DIR}/*.c")

# Banco de rendimiento (CONFIG_WRO_PERF_BENCH): mide el barrido del controlador, el plan del IT y el
# A* del parqueo con datos sinteticos, sin sensores. Es la unica forma de medir en la placa sin LiDAR.
set(WRO_PERF_SRC "")
if(CONFIG_WRO_PERF_BENCH)
    list(APPEND WRO_PERF_SRC "${WRO_HW_DIR}/perf_bench.c")
endif()

# Los mismos drivers que el P4: LEDC (motores y servo), PCNT (encoder), UART (LiDAR, servo y
# camara), I2C (IMU, ToF) y USB-Serial-JTAG (consola) existen en el ESP32-S3. hw_camera.c
# compila sin el host USB porque CONFIG_WRO_CAM_USB=n en sdkconfig.defaults.
idf_component_register(
    SRCS
        "${WRO_HW_DIR}/app_main.c"
        "${WRO_HW_DIR}/hw_motors.c"
        "${WRO_HW_DIR}/hw_steering.c"
        "${WRO_HW_DIR}/scs_protocol.c"
        "${WRO_HW_DIR}/hw_lidar.c"
        "${WRO_HW_DIR}/hw_encoders.c"
        "${WRO_HW_DIR}/hw_imu.c"
        "${WRO_HW_DIR}/hw_tof.c"
        "${WRO_HW_DIR}/hw_camera.c"
        "${WRO_HW_DIR}/hw_espnow.c"
        "${WRO_HW_DIR}/remote_link.c"
        ${WRO_PERF_SRC}
        ${WRO_CORE_SRC}
        "${WRO_ORCHESTRATOR_DIR}/p4_runtime.c"
        "${WRO_ORCHESTRATOR_DIR}/wro_controller.c"
        "${WRO_ORCHESTRATOR_DIR}/lap_mission.c"
        "${WRO_SHARED_DIR}/config_fields.c"
        "${WRO_SHARED_DIR}/sensor_table_protocol.c"
    INCLUDE_DIRS
        "${WRO_HW_DIR}"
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
