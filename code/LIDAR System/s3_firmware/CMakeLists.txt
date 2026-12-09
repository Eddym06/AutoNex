cmake_minimum_required(VERSION 3.16)

# Cerebro del carrito en ESP32-S3 (la placa ESP32-S3-CAM con el conector de camara vacio).
# El C del robot y los drivers son LOS MISMOS que en p4_firmware: este proyecto no duplica
# fuentes, compila desde ../../p4_firmware/main, ../../main y ../../orchestrator.
# Lo que cambia es SOLO el target, los pines/consola (sdkconfig.defaults) y la camara sin
# host USB (en el S3 hay un unico PHY, el de la consola y el flasheo).
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
endif()
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.s3")
endif()
set(IDF_TARGET "esp32s3")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(wro_s3)
