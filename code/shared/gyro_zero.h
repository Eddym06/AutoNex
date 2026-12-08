#ifndef GYRO_ZERO_H
#define GYRO_ZERO_H

#include <stdbool.h>
#include <stdint.h>

/* Re-medicion del sesgo del giroscopio con el carro quieto. Cada ventana de 2 s en la que el
 * llamador asegura que no hay movimiento (motor sin orden y encoder fijo) y el giroscopio se
 * mantiene estable y cerca de cero, la media de la ventana es sesgo que sobra y se resta.
 * Un giro real (a mano) supera los limites y la ventana se descarta. */
#define GYRO_ZERO_WINDOW_US  2000000ULL
#define GYRO_ZERO_MAX_MEAN   1.0f      /* dps: mas que esto es giro, no sesgo */
#define GYRO_ZERO_MAX_SPREAD 2.5f      /* dps entre la muestra mas baja y la mas alta */
#define GYRO_ZERO_MIN_COUNT  100u

typedef struct {
    uint64_t start_us;
    double sum;
    float lo, hi;
    uint32_t n;
} gyro_zero_t;

/* rate_dps: lectura ya sin el sesgo actual. Devuelve true y deja en *extra_bias_dps lo que
 * hay que sumar al sesgo cuando se completa una ventana quieta. */
static inline bool gyro_zero_update(gyro_zero_t *g, uint64_t t_us, float rate_dps, bool still,
                                    float *extra_bias_dps)
{
    if (!still) { g->n = 0; return false; }
    if (!g->n) { g->start_us = t_us; g->sum = 0.0; g->lo = g->hi = rate_dps; }
    g->sum += rate_dps;
    if (rate_dps < g->lo) g->lo = rate_dps;
    if (rate_dps > g->hi) g->hi = rate_dps;
    ++g->n;
    if (g->hi - g->lo > GYRO_ZERO_MAX_SPREAD) { g->n = 0; return false; }
    if (t_us - g->start_us < GYRO_ZERO_WINDOW_US) return false;
    const float mean = (float)(g->sum / (double)g->n);
    const bool ok = g->n >= GYRO_ZERO_MIN_COUNT && mean < GYRO_ZERO_MAX_MEAN && mean > -GYRO_ZERO_MAX_MEAN;
    g->n = 0;
    if (ok) *extra_bias_dps = mean;
    return ok;
}
#endif
