set(ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
set(VISION_DIR "${ROOT}/Vision System/main")
set(SHARED_DIR "${ROOT}/shared")
set(ROBOT_DIR "${ROOT}/S3 Robot/main")

idf_component_register(
    SRCS
        "cam_diag.c"
        "${VISION_DIR}/camera_source.c" "${VISION_DIR}/vision.c" "${VISION_DIR}/vision_table.c"
        "${VISION_DIR}/vision_settings.c" "${VISION_DIR}/vision_config_cmd.c"
        "${SHARED_DIR}/config_fields.c" "${SHARED_DIR}/sensor_table_protocol.c"
    INCLUDE_DIRS "." "${VISION_DIR}" "${SHARED_DIR}" "${ROBOT_DIR}"
    REQUIRES driver esp_driver_uart esp_timer nvs_flash esp32-camera mbedtls
             esp_wifi esp_netif esp_event esp_http_server lwip
)
