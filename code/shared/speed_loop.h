#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

#include <math.h>
#include <stdbool.h>

/* Velocidad en lazo cerrado con el encoder para un motor que no arranca a poco ciclo.
 * Anticipacion segun la velocidad pedida + PI sobre |velocidad|, con patada de arranque y a potencia
 * plena si hace falta; si va muy por encima de lo pedido corta para frenar. La salida es el ciclo de
 * trabajo (0..1) y el sentido lo pone quien llama. `stalled` queda en true si empuja a fondo y no se mueve. */
#define SPEED_MIN_TARGET   28.0f     /* cm/s: por debajo el motor va a tirones */
/* Minimo en las maniobras de parqueo: a 28 cm/s el carro se pasa de cada arco ~4 cm (latencia de ~150 ms) y toca los topes (simulado:
 * 0 de 8 parqueos). El motor despega al ~58 % de PWM y da ~16 cm/s (medido el 8-dic), asi que 18 es alcanzable. Quien llama lo pone
 * en speed_loop_t.min_target durante el parqueo; 0 = SPEED_MIN_TARGET. */
#define SPEED_MIN_TARGET_PARK 18.0f
#define SPEED_BASE_DUTY    0.55f     /* anticipacion: base + parte proporcional a la velocidad pedida */
#define SPEED_FF_DUTY      0.40f     /* lo que anade pedir SPEED_FULL_CM_S */
#define SPEED_FULL_CM_S    135.0f
#define SPEED_MIN_DUTY     0.35f
#define SPEED_KP           0.008f    /* ciclo por cm/s de error */
#define SPEED_KI           0.016f    /* ciclo por cm de error acumulado */
#define SPEED_KICK_S       0.25f
#define SPEED_KICK_DUTY    0.70f     /* arranque: justo sobre el 58 % donde el motor despega (medido 8-dic: a 100 % llegaba a 77 cm/s en 120 ms) */
#define SPEED_COAST_MARGIN 4.0f      /* cm/s por encima de lo pedido a partir de los que se suelta el motor para dejar que la rampa de frenada lo alcance */
#define SPEED_STALL_S      1.5f

typedef struct {
    float integ, kick_s, stall_s;
    int dir;
    bool stalled, coast;
    float min_target;   /* cm/s; 0 = SPEED_MIN_TARGET. Lo fija quien llama antes de cada paso (sobrevive al cambio de sentido) */
} speed_loop_t;

static inline float speed_loop_update(speed_loop_t *s, float target_cm_s, float measured_cm_s, float dt)
{
    const int dir = (target_cm_s > 0.5f) - (target_cm_s < -0.5f);
    const float min_target = s->min_target > 0.0f ? s->min_target : SPEED_MIN_TARGET;
    if (!dir) { *s = (speed_loop_t){0}; s->min_target = min_target; return 0.0f; }
    if (dir != s->dir) { *s = (speed_loop_t){0}; s->dir = dir; s->kick_s = SPEED_KICK_S; s->min_target = min_target; }
    const float target = fmaxf(fabsf(target_cm_s), min_target);
    const float meas = fabsf(measured_cm_s);
    if (s->kick_s > 0.0f) {
        s->kick_s = meas > 0.5f * target ? 0.0f : s->kick_s - dt;
        if (s->kick_s > 0.0f) return SPEED_KICK_DUTY;
    }
    const float err = target - meas;
    /* Demasiado rapido: sin empuje hasta volver a la orden (histeresis para no oscilar). Asi la velocidad baja con la rampa de frenada. */
    if (err < -SPEED_COAST_MARGIN) s->coast = true; else if (err > -1.0f) s->coast = false;
    if (s->coast) {
        s->integ = fminf(0.40f, fmaxf(-0.27f, s->integ + SPEED_KI * err * dt));   /* sigue aprendiendo hacia abajo: sin esto vuelve a empujar de mas */
        s->stall_s = 0.0f;
        return 0.0f;
    }
    s->integ = fminf(0.40f, fmaxf(-0.27f, s->integ + SPEED_KI * err * dt));
    const float ff = SPEED_BASE_DUTY + SPEED_FF_DUTY * fminf(1.0f, target / SPEED_FULL_CM_S);
    const float duty = fminf(1.0f, fmaxf(SPEED_MIN_DUTY, ff + SPEED_KP * err + s->integ));
    s->stall_s = (duty > 0.9f && meas < 4.0f) ? s->stall_s + dt : 0.0f;
    if (s->stall_s > SPEED_STALL_S) s->stalled = true;
    return duty;
}
#endif
