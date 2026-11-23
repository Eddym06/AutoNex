/* Stub minimo de tareas de FreeRTOS para las pruebas nativas: el retardo no hace
 * nada, porque el banco ejecuta el arranque de los motores sin temporizador real. */
#ifndef FREERTOS_TASK_STUB_H
#define FREERTOS_TASK_STUB_H

#include <stdint.h>

#include "FreeRTOS.h"

static inline void vTaskDelay(uint32_t ticks) { (void)ticks; }

#endif
