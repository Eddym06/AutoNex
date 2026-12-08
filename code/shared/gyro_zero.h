#ifndef GYRO_ZERO_H
#define GYRO_ZERO_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Sesgo del giroscopio a prueba de vibraciones: al arrancar y cada vez que el carro esta quieto.
 *
 * La vibracion (golpes, motor) tiene picos grandes pero promedia cero; un giro real o un sensor
 * que aun se asienta mueven el promedio. Por eso no se mira el pico sino si los cuatro cuartos
 * de la ventana dan la misma media. Medido en el carro golpeando la mesa: picos de 9 dps y
 * cuartos que difieren como maximo 0,22 dps (un tono puro del mismo tamano llega a 0,4). */
#define GYRO_ZERO_WINDOW_US  2000000ULL
#define GYRO_BOOT_WINDOW_US  1000000ULL
#define GYRO_MAX_QUARTER_DIF 0.5f      /* dps entre las medias de los cuartos */
#define GYRO_MAX_PEAKS       30.0f     /* dps de pico a pico: mas que esto es un movimiento */
#define GYRO_ZERO_MAX_MEAN   1.0f      /* en reposo, mas que esto es giro y no sesgo */
#define GYRO_MIN_COUNT       100u
#define GYRO_BOOT_AGREE      0.1f      /* dos ventanas seguidas deben coincidir */

typedef struct {
    uint64_t start_us;
    double sum[4], sq;
    uint32_t cnt[4], n;
    float lo, hi;
} gyro_win_t;

typedef struct {
    float mean, quarter_dif, rms, peaks;
    uint32_t n;
} gyro_stats_t;

/* Acumula una muestra; true cuando se completa la ventana (y deja el resumen en *out). */
static inline bool gyro_win_add(gyro_win_t *w, uint64_t t_us, float v, uint64_t window_us, gyro_stats_t *out)
{
    if (!w->n) {
        *w = (gyro_win_t){0};
        w->start_us = t_us;
        w->lo = w->hi = v;
    }
    uint64_t q = (t_us - w->start_us) * 4u / window_us;
    if (q > 3u) q = 3u;
    w->sum[q] += v;
    ++w->cnt[q];
    w->sq += (double)v * v;
    ++w->n;
    if (v < w->lo) w->lo = v;
    if (v > w->hi) w->hi = v;
    if (t_us - w->start_us < window_us) return false;
    double total = 0.0;
    float lo = INFINITY, hi = -INFINITY;
    for (int i = 0; i < 4; ++i) {
        total += w->sum[i];
        if (!w->cnt[i]) { hi = INFINITY; continue; }     /* hueco en la lectura: no es fiable */
        const float m = (float)(w->sum[i] / w->cnt[i]);
        if (m < lo) lo = m;
        if (m > hi) hi = m;
    }
    out->n = w->n;
    out->mean = (float)(total / w->n);
    out->quarter_dif = hi - lo;
    const double var = w->sq / w->n - (double)out->mean * out->mean;
    out->rms = var > 0.0 ? (float)sqrt(var) : 0.0f;
    out->peaks = w->hi - w->lo;
    w->n = 0;
    return true;
}

static inline bool gyro_stats_steady(const gyro_stats_t *s)
{
    return s->n >= GYRO_MIN_COUNT && s->quarter_dif < GYRO_MAX_QUARTER_DIF && s->peaks < GYRO_MAX_PEAKS;
}

/* En reposo. rate_dps: lectura ya sin el sesgo actual. `still`: el llamador asegura motor sin
 * orden y encoder fijo. Devuelve true y deja en *extra_bias_dps lo que hay que sumar al sesgo. */
typedef struct { gyro_win_t win; } gyro_zero_t;

static inline bool gyro_zero_update(gyro_zero_t *g, uint64_t t_us, float rate_dps, bool still,
                                    float *extra_bias_dps)
{
    gyro_stats_t s;
    if (!still) { g->win.n = 0; return false; }
    if (!gyro_win_add(&g->win, t_us, rate_dps, GYRO_ZERO_WINDOW_US, &s)) return false;
    if (!gyro_stats_steady(&s) || fabsf(s.mean) >= GYRO_ZERO_MAX_MEAN) return false;
    *extra_bias_dps = s.mean;
    return true;
}

/* Al arrancar (sin sesgo previo): se le da cada ventana de GYRO_BOOT_WINDOW_US. Devuelve true
 * cuando dos ventanas estables seguidas coinciden; *bias queda siempre con la mejor estimacion. */
typedef struct {
    float prev_mean, best_dif;
    bool have_prev, have_best;
} gyro_boot_t;

static inline bool gyro_boot_window(gyro_boot_t *b, const gyro_stats_t *s, float *bias)
{
    if (!b->have_best || s->quarter_dif < b->best_dif) {
        b->have_best = true;
        b->best_dif = s->quarter_dif;
        *bias = s->mean;
    }
    if (!gyro_stats_steady(s)) { b->have_prev = false; return false; }
    const bool agree = b->have_prev && fabsf(s->mean - b->prev_mean) < GYRO_BOOT_AGREE;
    if (agree) *bias = 0.5f * (s->mean + b->prev_mean);
    b->prev_mean = s->mean;
    b->have_prev = true;
    return agree;
}
#endif
