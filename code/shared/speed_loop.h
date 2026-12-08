#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

#include <math.h>
#include <stdbool.h>

/* Velocidad en lazo cerrado con el encoder para un motor que no arranca a poco ciclo.
 * PI sobre |velocidad| con patada de arranque; la salida es el ciclo de trabajo (0..1) y el
 * sentido lo pone quien llama. `stalled` queda en true si empuja a fondo y no se mueve. */
#define SPEED_MIN_TARGET   28.0f     /* cm/s: por debajo el motor va a tirones */
#define SPEED_BASE_DUTY    0.62f
#define SPEED_MIN_DUTY     0.35f
#define SPEED_KP           0.006f    /* ciclo por cm/s de error */
#define SPEED_KI           0.012f    /* ciclo por cm de error acumulado */
#define SPEED_KICK_S       0.25f
#define SPEED_STALL_S      1.5f

typedef struct {
    float integ, kick_s, stall_s;
    int dir;
    bool stalled;
} speed_loop_t;

static inline float speed_loop_update(speed_loop_t *s, float target_cm_s, float measured_cm_s, float dt)
{
    const int dir = (target_cm_s > 0.5f) - (target_cm_s < -0.5f);
    if (!dir) { *s = (speed_loop_t){0}; return 0.0f; }
    if (dir != s->dir) { *s = (speed_loop_t){0}; s->dir = dir; s->kick_s = SPEED_KICK_S; }
    const float target = fmaxf(fabsf(target_cm_s), SPEED_MIN_TARGET);
    const float meas = fabsf(measured_cm_s);
    if (s->kick_s > 0.0f) {
        s->kick_s = meas > 0.7f * target ? 0.0f : s->kick_s - dt;
        if (s->kick_s > 0.0f) return 1.0f;
    }
    const float err = target - meas;
    s->integ = fminf(0.38f, fmaxf(-0.27f, s->integ + SPEED_KI * err * dt));
    const float duty = fminf(1.0f, fmaxf(SPEED_MIN_DUTY, SPEED_BASE_DUTY + SPEED_KP * err + s->integ));
    s->stall_s = (duty > 0.9f && meas < 4.0f) ? s->stall_s + dt : 0.0f;
    if (s->stall_s > SPEED_STALL_S) s->stalled = true;
    return duty;
}
#endif
