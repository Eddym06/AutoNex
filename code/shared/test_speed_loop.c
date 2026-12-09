/*   gcc -std=c11 -Wall -Wextra -Werror -I code/shared code/shared/test_speed_loop.c -lm -o t && ./t */
#include <assert.h>
#include <stdio.h>
#include "speed_loop.h"

/* Motor de juguete (despega cerca del 58 % como el real): no arranca bajo `start`; rodando da (duty - friction) * gain cm/s. */
static float run(float target, float start, float friction, float gain, speed_loop_t *s, float *duty)
{
    float v = 0.0f;
    for (int i = 0; i < 300; ++i) {                     /* 6 s a 50 Hz */
        *duty = speed_loop_update(s, target, v, 0.02f);
        const bool moves = *duty >= start || (v > 1.0f && *duty > friction);
        const float goal = moves ? (*duty - friction) * gain : 0.0f;
        v += (goal - v) * 0.2f;
    }
    return v;
}

int main(void)
{
    speed_loop_t s = {0};
    float d;
    assert(fabsf(run(34, 0.6f, 0.45f, 220, &s, &d) - 34) < 3 && !s.stalled);   /* arranca y regula */
    s = (speed_loop_t){0};
    assert(fabsf(run(34, 0.6f, 0.30f, 160, &s, &d) - 34) < 3);
    s = (speed_loop_t){0};
    assert(fabsf(run(10, 0.6f, 0.45f, 220, &s, &d) - SPEED_MIN_TARGET) < 3);   /* minimo */
    s = (speed_loop_t){0};
    s.min_target = SPEED_MIN_TARGET_PARK;                                       /* parqueo: minimo mas bajo */
    { const float v = run(8, 0.6f, 0.45f, 220, &s, &d); printf("parqueo: orden 8 -> %.1f cm/s\n", (double)v);
      assert(fabsf(v - SPEED_MIN_TARGET_PARK) < 5 && s.min_target == SPEED_MIN_TARGET_PARK); }
    s = (speed_loop_t){0};
    assert(fabsf(run(120, 0.6f, 0.45f, 220, &s, &d) - 120) < 4 && d > 0.9f);    /* rapido: casi a fondo */
    s.kick_s = 0.0f;
    assert(speed_loop_update(&s, 40, 120, 0.02f) == 0.0f);                      /* frenar: sin empuje */
    s = (speed_loop_t){0};
    assert(run(34, 2.0f, 2.0f, 200, &s, &d) < 1 && s.stalled);                  /* rueda trabada */
    assert(speed_loop_update(&s, 0, 0, 0.02f) == 0.0f && !s.stalled);
    assert(speed_loop_update(&s, -34, 0, 0.02f) == SPEED_KICK_DUTY && s.dir == -1);        /* patada en reversa */
    puts("PASS: lazo de velocidad");
    return 0;
}
