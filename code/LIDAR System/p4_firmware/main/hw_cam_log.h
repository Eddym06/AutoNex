#ifndef HW_CAM_LOG_H
#define HW_CAM_LOG_H

#include <stdint.h>

#include "camera_table_receiver.h"

/* Camara del S3 por I2C SOLO PARA REGISTRO: se lee lo que ve y se guarda. Nada de esto llega al
 * controlador, asi que no cambia como maneja el carro. */
void hw_cam_log_init(void);
/* Ultima tabla recibida. Devuelve su antiguedad en ms (UINT32_MAX si aun no llego ninguna). */
uint32_t hw_cam_log_last(camera_table_t *out);
/* Tablas validas recibidas, bytes leidos y lecturas I2C fallidas desde el arranque. */
void hw_cam_log_stats(uint32_t *tables, uint32_t *bytes, uint32_t *errors);

#endif
