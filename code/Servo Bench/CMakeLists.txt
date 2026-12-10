cmake_minimum_required(VERSION 3.16)

# Banco de direccion AutoNex: mueve SOLO el servo SCS0009 del coche y publica su posicion
# real por el USB nativo del ESP32-S3-CAM (el cerebro). No arranca motores ni navegacion:
# el coche se queda quieto en el piso mientras se mide.
#
# La sdkconfig va en un archivo propio para no pisar la del firmware de mision.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
endif()
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.bench")
endif()
set(IDF_TARGET "esp32s3")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(servo_bench)
