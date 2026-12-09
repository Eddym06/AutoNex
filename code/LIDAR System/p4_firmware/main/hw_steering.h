#ifndef HW_STEERING_H
#define HW_STEERING_H

#include <stdbool.h>
#include <stdint.h>

/* Angulo de direccion efectivo: derecha positivo. Limites de rueda y posiciones SCS medidas. */
bool hw_steering_init(void);
bool hw_steering_ready(void);
void hw_steering_set(float degrees);
/* Lee la posicion real del servo (SCS PRESENT_POSITION) y la convierte a grados con la misma calibracion. false si no responde. */
bool hw_steering_read(uint16_t *pos, float *degrees);

#endif
