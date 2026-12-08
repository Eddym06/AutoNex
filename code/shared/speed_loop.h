#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

#include <math.h>
#include <stdbool.h>

/* Velocidad en lazo cerrado con el encoder para un motor que no arranca a poco ciclo.
 * Anticipacion segun la velocidad pedida + PI sobre |velocidad|, con patada de arranque y a potencia
 * plena si hace falta; si va muy por encima de lo pedido corta para frenar. La salida es el ciclo de
 * trabajo (0..1) y el sentido lo pone quien llama. `stalled` queda en true si empuja a fondo y no se mueve. */
#define SPEED_MIN_TARGET   28.0f     /* cm/s: por debajo el motor va a tirones */
#define SPEED_BASE_DUTY    0.55f     /* anticipacion: base + parte proporcional a la velocidad pedida */
#define SPEED_FF_DUTY      0.40f     /* lo que anade pedir SPEED_FULL_CM_S */
#define SPEED_FULL_CM_S    135.0f
#define SPEED_MIN_DUTY     0.35f
#define SPEED_KP           0.008f    /* ciclo por cm/s de error */
#define SPEED_KI           0.016f    /* ciclo por cm de error acumulado */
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
    if (meas > 1.25f * target + 8.0f) { s->stall_s = 0.0f; return 0.0f; }   /* demasiado rapido: sin empuje */
    s->integ = fminf(0.40f, fmaxf(-0.27f, s->integ + SPEED_KI * err * dt));
    const float ff = SPEED_BASE_DUTY + SPEED_FF_DUTY * fminf(1.0f, target / SPEED_FULL_CM_S);
    const float duty = fminf(1.0f, fmaxf(SPEED_MIN_DUTY, ff + SPEED_KP * err + s->integ));
    s->stall_s = (duty > 0.9f && meas < 4.0f) ? s->stall_s + dt : 0.0f;
    if (s->stall_s > SPEED_STALL_S) s->stalled = true;
    return duty;
}
#endif
