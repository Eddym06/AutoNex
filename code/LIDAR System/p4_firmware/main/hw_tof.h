#ifndef HW_TOF_H
#define HW_TOF_H

#include <stdbool.h>
#include <stdint.h>

/* ToF de la placa VL53L0/1XV2 en su propio bus I2C (CONFIG_WRO_TOF_SDA_GPIO=5 / SCL=6; con -1 comparte el del IMU, SDA46/SCL47).
 * Detecta solo si el chip es VL53L0X o VL53L1X. Direccion: CONFIG_WRO_TOF_ADDR; si no es 0x29
 * (la de fabrica, que el chip recupera al quitarle la alimentacion) se reasigna en cada arranque.
 * Llamar despues de hw_imu_init(). */
void hw_tof_init(void);

/* Llamar en el bucle principal: no espera a la medida. Si el sensor falta o deja de dar
 * muestras, lo reinicia cada 2 s. */
void hw_tof_poll(void);

/* Correccion (mm) que se suma a la lectura: arranca con CONFIG_WRO_TOF_OFFSET_MM y se puede cambiar en marcha. */
void hw_tof_set_offset_mm(int mm);
int hw_tof_offset_mm(void);

/* Ultima distancia en mm. false si no hay una lectura valida de los ultimos 300 ms
 * (sensor ausente, objeto fuera de alcance o medida rechazada). */
bool hw_tof_distance_mm(uint16_t *mm);

/* Muestra nueva desde la ultima llamada (cada una se entrega una vez): distancia en mm, si tenia eco y su instante. Para el
 * controlador (wro_controller_tof). false si no hay muestra nueva. */
bool hw_tof_take(uint16_t *mm, bool *valid, uint64_t *t_us);

#endif
