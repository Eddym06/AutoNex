#ifndef LAP_MISSION_H
#define LAP_MISSION_H

#include "p4_runtime.h"

/* Vuelta libre: el controlador de la mision configurado para UNA vuelta sin letreros ni parqueo. */
typedef struct {
    p4_runtime_t rt;
} lap_mission_t;

/* steer_left_deg / steer_right_deg: tope real del varillaje a cada lado. */
void lap_mission_config(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg);
void lap_mission_init(lap_mission_t *m, const p4_hal_t *hal, const wro_controller_config_t *cfg);
void lap_mission_step(lap_mission_t *m);
bool lap_mission_done(const lap_mission_t *m);

#endif
