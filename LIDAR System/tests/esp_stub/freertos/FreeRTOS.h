/* Stub minimo de FreeRTOS para compilar hw_motors.c en las pruebas nativas
 * (LIDAR System/tests/esp_stub). Solo cubre lo que usa ese archivo: pdMS_TO_TICKS
 * y vTaskDelay (ver freertos/task.h). */
#ifndef FREERTOS_STUB_H
#define FREERTOS_STUB_H

#include <stdint.h>

#define portTICK_PERIOD_MS 1u
#define pdMS_TO_TICKS(ms) ((uint32_t)(ms) / portTICK_PERIOD_MS)

#endif
