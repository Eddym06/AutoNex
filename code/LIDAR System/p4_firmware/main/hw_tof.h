#ifndef HW_TOF_H
#define HW_TOF_H

#include <stdbool.h>
#include <stdint.h>

/* ToF de la placa VL53L0/1XV2 en el mismo bus I2C que el IMU (hw_imu_i2c_bus(), SDA46/SCL47).
 * Detecta solo si el chip es VL53L0X o VL53L1X. Direccion: CONFIG_WRO_TOF_ADDR; si no es 0x29
 * (la de fabrica, que el chip recupera al quitarle la alimentacion) se reasigna en cada arranque.
 * Llamar despues de hw_imu_init(). */
void hw_tof_init(void);

/* Llamar en el bucle principal: no espera a la medida. Si el sensor falta o deja de dar
 * muestras, lo reinicia cada 2 s. */
void hw_tof_poll(void);

/* Ultima distancia en mm. false si no hay una lectura valida de los ultimos 300 ms
 * (sensor ausente, objeto fuera de alcance o medida rechazada). */
bool hw_tof_distance_mm(uint16_t *mm);

#endif
