/*   gcc -std=c11 -Wall -Wextra -Werror -I code/shared code/shared/test_gyro_zero.c -lm -o t && ./t
 * Con un CSV grabado en el carro (t_us,dps,...) como argumento, ademas lo reproduce. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "gyro_zero.h"

#define HZ 400
#define PI_F 3.14159265f

/* Vibracion de `amp` dps a 23 Hz sobre un sesgo restante; `ramp` simula un giro que cambia. */
static float sample(float residual, float amp, float ramp, int i)
{
    const float t = (float)i / HZ;
    return residual + ramp * t + amp * sinf(2.0f * PI_F * 23.0f * t);
}

static float rest(float residual, float amp, float ramp, float secs, bool still)
{
    gyro_zero_t g = {0};
    float bias = 0.0f, extra;
    for (int i = 0; i < (int)(secs * HZ); ++i)
        if (gyro_zero_update(&g, (uint64_t)i * 1000000u / HZ, sample(residual, amp, ramp, i) - bias, still, &extra))
            bias += extra;
    return bias;
}

/* Arranque: sesgo `b` mas un transitorio que decae (sensor asentandose). Devuelve ventanas usadas. */
static int boot(float b, float settle, float amp, float *bias)
{
    gyro_boot_t bt = {0};
    gyro_win_t w = {0};
    gyro_stats_t s;
    int windows = 0;
    for (int i = 0; i < 8 * HZ; ++i) {
        const float v = sample(b + settle * expf(-(float)i / HZ), amp, 0.0f, i);
        if (!gyro_win_add(&w, (uint64_t)i * 1000000u / HZ, v, GYRO_BOOT_WINDOW_US, &s)) continue;
        ++windows;
        if (gyro_boot_window(&bt, &s, bias)) return windows;
    }
    return -windows;
}

int main(int argc, char **argv)
{
    assert(fabsf(rest(0.16f, 0.4f, 0.0f, 10, true) - 0.16f) < 0.02f);   /* deriva medida en el carro */
    assert(fabsf(rest(-0.7f, 0.4f, 0.0f, 10, true) + 0.7f) < 0.02f);
    assert(fabsf(rest(0.3f, 6.0f, 0.0f, 10, true) - 0.3f) < 0.05f);     /* golpes: igual corrige */
    assert(rest(0.16f, 0.4f, 0.0f, 1.5f, true) == 0.0f);               /* ventana incompleta */
    assert(rest(0.16f, 0.4f, 0.0f, 10, false) == 0.0f);                /* en marcha no se toca */
    assert(rest(15.0f, 0.4f, 0.0f, 10, true) == 0.0f);                 /* giro a mano */
    assert(rest(0.0f, 0.4f, 0.5f, 10, true) == 0.0f);                  /* giro que va cambiando */
    assert(rest(0.2f, 40.0f, 0.0f, 10, true) == 0.0f);                 /* sacudida */

    float b = 0.0f;
    assert(boot(-0.7f, 0.0f, 0.4f, &b) == 2 && fabsf(b + 0.7f) < 0.02f);
    assert(boot(-0.5f, 0.0f, 6.0f, &b) == 2 && fabsf(b + 0.5f) < 0.05f);  /* arranque con golpes */
    const int n = boot(-0.5f, -1.0f, 0.4f, &b);                           /* espera a que asiente */
    assert(n > 2 && fabsf(b + 0.5f) < 0.1f);

    if (argc > 1) {
        FILE *f = fopen(argv[1], "r");
        assert(f);
        char line[160];
        gyro_win_t w = {0};
        gyro_stats_t s;
        int total = 0, steady = 0;
        float lo = 1e9f, hi = -1e9f, peak = 0.0f;
        while (fgets(line, sizeof line, f)) {
            double t;
            float v;
            if (sscanf(line, "%lf,%f", &t, &v) != 2) continue;
            if (!gyro_win_add(&w, (uint64_t)t, v, GYRO_ZERO_WINDOW_US, &s)) continue;
            ++total;
            if (s.peaks > peak) peak = s.peaks;
            if (!gyro_stats_steady(&s)) continue;
            ++steady;
            if (s.mean < lo) lo = s.mean;
            if (s.mean > hi) hi = s.mean;
        }
        fclose(f);
        printf("%s: %d de %d ventanas validas, sesgo %+.3f..%+.3f dps, pico a pico max %.1f dps\n",
               argv[1], steady, total, lo, hi, peak);
    }
    puts("PASS: sesgo del giroscopio a prueba de vibraciones");
    return 0;
}
