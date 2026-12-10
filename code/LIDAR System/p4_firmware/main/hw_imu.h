#ifndef HW_IMU_H
#define HW_IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

/* Bus de sensores I2C_NUM_0 (SDA46/SCL47 por defecto): IMU y ToF (hw_tof.c).
 * El S3 conserva SDA7/SCL8 en I2C_NUM_1. */
i2c_master_bus_handle_t hw_imu_i2c_bus(void);

/* MPU-6050 (o clon MPU-6500, WHO_AM_I 0x70) por I2C; INT no se usa: se consulta por tiempo. Acelerometro y giroscopio en una lectura. */
void hw_imu_init(void);

/* Diagnostico: muestras leidas y la ultima velocidad angular (grados/s). */
void hw_imu_stats(uint32_t *samples, float *last_dps, uint32_t *errors);

/* Firma de p4_hal_t.poll_gyro: grados/s, horario positivo. false si no hay muestra nueva. */
bool hw_imu_poll_gyro(void *ctx, float *dps, uint64_t *t_us);

/* El llamador indica si el carro esta quieto (motor sin orden y encoder fijo): solo entonces se
 * vuelve a medir el sesgo del giroscopio. */
void hw_imu_set_still(bool still);
/* Sesgo que se esta restando ahora (grados/s, en el marco del chip). */
float hw_imu_bias_dps(void);

/* Vuelve a medir el sesgo del giroscopio (bloquea hasta 8 s; con el carro quieto y fuera de la corrida). */
void hw_imu_reset(void);

/* Ultimo acelerometro leido (g, en el marco del IMU). false si aun no hay. */
bool hw_imu_accel(float a_g[3]);

/* Signo del giroscopio (+1/-1): por defecto el de menuconfig; el calibrado se guarda en NVS. */
int hw_imu_sign(void);
void hw_imu_set_sign(int sign);

#endif
