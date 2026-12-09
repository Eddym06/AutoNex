#ifndef LAP_MISSION_H
#define LAP_MISSION_H

#include "p4_runtime.h"

/* Mision de competicion del P4. Es la MISMA configuracion que corre el simulador (core_ctrl_competition_defaults), asi que lo
 * que se valida alli es lo que se flashea.
 *
 * Modos (CONFIG_WRO_MISSION_MODE en el firmware; por defecto AUTONOMO):
 *   MISSION_AUTO            el robot decide solo: dentro del cajon al arrancar -> sale, 3 vueltas y vuelve a aparcar;
 *                           en el carril -> 3 vueltas, y si vio el cajon lo busca y aparca; si no, para en la seccion de salida.
 *   MISSION_OPEN            reto abierto: 3 vueltas y parar en la seccion de salida (sin parqueo).
 *   MISSION_OBSTACLES       reto con obstaculos sin parqueo (igual que el abierto; los letreros se tratan siempre).
 *   MISSION_OBSTACLES_PARK  arranca en el carril, 3 vueltas y aparca.
 *   MISSION_LOT_TO_LOT      arranca dentro del cajon, sale, 3 vueltas y vuelve a aparcar. */
typedef enum {
    MISSION_AUTO = 0,
    MISSION_OPEN = 1,
    MISSION_OBSTACLES = 2,
    MISSION_OBSTACLES_PARK = 3,
    MISSION_LOT_TO_LOT = 4
} mission_mode_t;

#define LAP_MISSION_LAPS 3
/* Rampas (cm/s2): subida y bajada de la velocidad ordenada de la IT, y los mismos topes en el perfil del plan. La subida vale
 * tambien fuera de la IT (cmd_accel_cm_s2). Medidas con el carro el 9-dic-2026 (docs/BANCO_GENERAL_2026-12-09.md). */
#define LAP_IT_ACCEL_CM_S2 150.0f
#define LAP_IT_BRAKE_CM_S2 180.0f
typedef struct {
    p4_runtime_t rt;
} lap_mission_t;

const char *mission_mode_name(mission_mode_t mode);
/* steer_left_deg / steer_right_deg: tope real del varillaje a cada lado. Modo autonomo. */
void lap_mission_config(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg);
void lap_mission_config_mode(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg, mission_mode_t mode);
void lap_mission_init(lap_mission_t *m, const p4_hal_t *hal, const wro_controller_config_t *cfg);
void lap_mission_step(lap_mission_t *m);
bool lap_mission_done(const lap_mission_t *m);
/* true mientras el carro debe seguir quieto buscando su posicion en el campo: esa busqueda tarda
 * cientos de ms por barrido y no se puede hacer rodando. Si no la encuentra, deja de buscar y el
 * carro sale sin IT. */
bool lap_mission_holding(lap_mission_t *m);

#endif
