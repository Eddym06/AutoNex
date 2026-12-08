#ifndef HW_ENCODERS_H
#define HW_ENCODERS_H

#include <stdint.h>

#include "wro_controller.h"

/* Encoder del eje motriz comun: cuadratura x4 con A y B, o un solo canal en B (x2) con A = -1. */
void hw_encoders_init(void);
bool hw_encoders_ready(void);

/* Sentido ordenado al motor (+ avance, - reversa, 0 conserva). Necesario con un solo canal. */
void hw_encoders_set_direction(int left_dir, int right_dir);

/* Entrega el angulo acumulado del eje al controlador cuando esta calibrado. */
void hw_encoders_feed(wro_controller_t *c, uint64_t t_us);

/* Cuentas acumuladas del eje (positivo = avance). false si el encoder no esta listo. */
/* Cuentas por vuelta del eje del reductor segun los canales usados. */
int hw_encoders_counts_per_rev(void);
bool hw_encoders_counts(int32_t *counts);

/* Diagnostico: posicion con signo de cada rueda (metros). */
void hw_encoders_position_m(float *left_m, float *right_m);

#endif
