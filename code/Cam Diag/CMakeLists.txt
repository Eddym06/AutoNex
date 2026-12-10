cmake_minimum_required(VERSION 3.16)

# Diagnostico de la camara del ESP32-S3-CAM, sin WiFi ni enlace con el cerebro:
# imprime por el USB nativo lo que ve la vision (color, centro, ancho y distancia de
# cada objeto) y vuelca el cuadro a pedido (JPEG o RGB565 crudo) para juzgar colores.
# Reutiliza las fuentes de "Vision System" y "shared"; no las copia.
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.camdiag")
endif()
set(IDF_TARGET "esp32s3")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(cam_diag)
