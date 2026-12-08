/*   gcc -std=c11 -Wall -Wextra -Werror -I code/shared code/shared/test_gyro_zero.c -lm -o t && ./t */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "gyro_zero.h"

/* Simula `secs` a 150 Hz y devuelve cuanto sesgo se corrigio. */
static float run(float residual, float noise, float secs, bool still)
{
    gyro_zero_t g = {0};
    float bias = 0.0f, extra;
    for (int i = 0; i < (int)(secs * 150.0f); ++i) {
        const float rate = residual - bias + ((i & 1) ? noise : -noise);
        if (gyro_zero_update(&g, (uint64_t)i * 6667u, rate, still, &extra)) bias += extra;
    }
    return bias;
}

int main(void)
{
    assert(fabsf(run(0.16f, 0.4f, 10.0f, true) - 0.16f) < 0.01f);   /* deriva medida en el carro */
    assert(fabsf(run(-0.7f, 0.4f, 10.0f, true) + 0.7f) < 0.01f);
    assert(run(0.16f, 0.4f, 1.5f, true) == 0.0f);                   /* ventana incompleta */
    assert(run(0.16f, 0.4f, 10.0f, false) == 0.0f);                 /* en marcha no se toca */
    assert(run(15.0f, 0.4f, 10.0f, true) == 0.0f);                  /* giro a mano */
    assert(run(0.2f, 3.0f, 10.0f, true) == 0.0f);                   /* vibracion */
    puts("PASS: correccion de sesgo en reposo");
    return 0;
}
