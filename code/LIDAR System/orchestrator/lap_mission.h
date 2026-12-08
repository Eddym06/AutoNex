#ifndef LAP_MISSION_H
#define LAP_MISSION_H

#include "p4_runtime.h"

/* Vueltas libres: el controlador de la mision sin letreros ni parqueo. La primera vuelta construye
 * el mapa; en las siguientes manda la trayectoria inteligente (IT). */
#define LAP_MISSION_LAPS 3
/* Rampas de IT (cm/s2): subida y bajada de la velocidad ordenada, y los mismos topes en el perfil del plan. */
#define LAP_IT_ACCEL_CM_S2 150.0f
#define LAP_IT_BRAKE_CM_S2 180.0f
typedef struct {
    p4_runtime_t rt;
} lap_mission_t;

/* steer_left_deg / steer_right_deg: tope real del varillaje a cada lado. */
void lap_mission_config(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg);
void lap_mission_init(lap_mission_t *m, const p4_hal_t *hal, const wro_controller_config_t *cfg);
void lap_mission_step(lap_mission_t *m);
bool lap_mission_done(const lap_mission_t *m);
/* true mientras el carro debe seguir quieto buscando su posicion en el campo: esa busqueda tarda
 * cientos de ms por barrido y no se puede hacer rodando. Si no la encuentra, deja de buscar y el
 * carro sale sin IT. */
bool lap_mission_holding(lap_mission_t *m);

#endif
