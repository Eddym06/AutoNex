cmake_minimum_required(VERSION 3.16)

# Firmware del ESP32-P4 del carrito. Compila el C de "LIDAR System/main" y "shared" tal cual,
# y los drivers de hardware de "main/" (pines y parametros en menuconfig: "WRO - pines y hardware del P4").
# Rama Prueba-1: "idf.py build flash" a secas ya usa los pines del chasis y el enlace remoto.
# El sdkconfig propio evita arrastrar uno viejo de otra rama.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.test;sdkconfig.remote")
endif()
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.prueba1")
endif()
set(IDF_TARGET "esp32p4")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(wro_p4)
