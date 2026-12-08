#ifndef AXLE_ENCODER_H
#define AXLE_ENCODER_H

#include <stdint.h>

/* Cuentas x4 del motorreductor convertidas a grados medios del diferencial. */
static inline float axle_encoder_degrees(int32_t counts, float counts_per_output_rev,
                                         float drive_teeth, float driven_teeth, int sign)
{
    if (!(counts_per_output_rev > 0) || !(drive_teeth > 0) || !(driven_teeth > 0)) return 0.0f;
    return (sign < 0 ? -1.0f : 1.0f) * (float)counts * 360.0f * drive_teeth /
           (counts_per_output_rev * driven_teeth);
}
/* Encoder de un solo canal: el PCNT solo suma. El sentido lo pone la orden del motor; al
 * cambiarlo, lo contado hasta ese momento se asigna con el sentido anterior. Rodando sin orden
 * se conserva el ultimo (arranca en avance, para empujarlo a mano). */
typedef struct {
    int32_t last_raw, total;
    int dir;                  /* +1 avance, -1 reversa; 0 = aun sin fijar (avance) */
} axle_sense_t;

static inline int32_t axle_sense_update(axle_sense_t *s, int32_t raw)
{
    s->total += (s->dir < 0 ? -1 : 1) * (raw - s->last_raw);
    s->last_raw = raw;
    return s->total;
}

static inline void axle_sense_set_dir(axle_sense_t *s, int32_t raw, int dir)
{
    if (!dir) return;
    axle_sense_update(s, raw);
    s->dir = dir < 0 ? -1 : 1;
}
#endif
