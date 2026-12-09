#include "lap_mission.h"

#include <math.h>

const char *mission_mode_name(mission_mode_t mode)
{
    switch (mode) {
    case MISSION_AUTO: return "AUTONOMO";
    case MISSION_OPEN: return "vuelta libre";
    case MISSION_OBSTACLES: return "obstaculos sin parqueo";
    case MISSION_OBSTACLES_PARK: return "obstaculos y aparcar";
    case MISSION_LOT_TO_LOT: return "del cajon al cajon";
    default: return "?";
    }
}

void lap_mission_config(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg)
{
    lap_mission_config_mode(cfg, steer_left_deg, steer_right_deg, MISSION_AUTO);
}

void lap_mission_config_mode(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg, mission_mode_t mode)
{
    wro_controller_config_default(cfg);
    cfg->laps = LAP_MISSION_LAPS;
    /* IT: planifica trayectoria y velocidad tras la primera vuelta. El plan lo calcula otra tarea. */
    cfg->it_enabled = true;
    cfg->it_external_worker = true;
    cfg->it.v_max_cm_s = 125.0f;        /* cerca del tope real del motor */
    /* Rampas: en la corrida real la orden saltaba de 40 a 125 cm/s en 0,2 s y bajaba de 125 a 75 en un barrido; el eje trasero derrapaba al salir de la
     * curva y al frenar para la siguiente. Aceleracion y frenada limitadas en la orden y en el perfil del plan; medidas en el carro el 9-dic-2026:
     * con shared/speed_loop.h el motor sigue la rampa con ~100 ms de retraso. Fuera de la IT el avance tambien sube con la rampa (cmd_accel_cm_s2). */
    cfg->it_accel_cm_s2 = LAP_IT_ACCEL_CM_S2;
    cfg->it_decel_cm_s2 = LAP_IT_BRAKE_CM_S2;
    cfg->it.a_motor_cm_s2 = LAP_IT_ACCEL_CM_S2;
    cfg->it.a_brake_cm_s2 = LAP_IT_BRAKE_CM_S2;
    cfg->cmd_accel_cm_s2 = LAP_IT_ACCEL_CM_S2;
    cfg->planner.speed_cm_s = 34.0f;    /* vuelta de mapa: validada con letreros en el simulador (ver local_obstacle_map.c) */
    /* Chasis Ackermann: sin giros en el sitio. El parqueo se hace con avances y reversas (A* en el nucleo 1). */
    cfg->pivot_enabled = false;
    cfg->sidestep_enabled = false;
    cfg->peek_enabled = false;
    cfg->park_ackermann = true;
    cfg->park_external_worker = true;
    cfg->park_exact_moves = false;      /* el lazo de velocidad del P4 no ejecuta avances exactos (no hay MIC) */
    /* Holgura de planeo del parqueo (la del A* y la de la comprobacion de cada arco, que usa
     * min(park_margin_cm, PARK_ENTRY_CHECK_MARGIN_CM)). Estuvo en 1,0 desde el 9-dic: eso dejaba la
     * comprobacion de arco en 1,0 y el morro tocaba el tope del extremo al entrar de culata (medido:
     * semilla 1 horaria y 4 horaria). Con 1,5 -lo medido el 22-nov- se arreglo; se restituye. */
    cfg->park_margin_cm = 1.5f;
    cfg->turnaround_enabled = false;    /* reglamento 2026 */
    cfg->odometry_enabled = true;
    cfg->odom.wheel_diameter_cm = 6.5f;
    /* IT necesita la pose en el campo (3 x 3 m, carril de 1 m). Las esquinas se siguen decidiendo
     * por el LiDAR y el giroscopio aunque la localizacion falle. */
    cfg->arena_enabled = true;
    cfg->arena_signs_enabled = true;    /* memoria de letreros en el campo (vueltas 2 y 3) */
    cfg->arena_gates_corners = false;
    /* ToF frontal: obstaculos por debajo del plano del LiDAR. Montaje: en el morro (medirlo y ajustar tof_forward_cm). */
    cfg->tof_enabled = true;
    cfg->tof_forward_cm = 22.2f;
    /* El driver del IMU ya entrega el giro sin sesgo. Si el controlador lo midiera entre el
     * encendido y START, contaria como sesgo el giro al colocar el carro en la pista. */
    cfg->gyro_min_samples = UINT32_MAX;
    /* El planificador no debe planear una curva que el varillaje no pueda seguir. */
    if (steer_left_deg > 0.0f && steer_right_deg > 0.0f) {
        const float limit = fminf(steer_left_deg, steer_right_deg);
        cfg->planner.steer_hard_deg = fminf(cfg->planner.steer_hard_deg, limit);
        cfg->planner.steer_soft_deg = fminf(cfg->planner.steer_soft_deg, cfg->planner.steer_hard_deg);
        cfg->planner.steer_nudge_deg = fminf(cfg->planner.steer_nudge_deg, cfg->planner.steer_soft_deg);
    }
    /* Que corrida: autonomo (decide el robot) o la que el equipo fije. */
    cfg->auto_mode = mode == MISSION_AUTO;
    cfg->parking_enabled = mode == MISSION_OBSTACLES_PARK || mode == MISSION_LOT_TO_LOT;
    cfg->start_in_lot = mode == MISSION_LOT_TO_LOT;
}

void lap_mission_init(lap_mission_t *m, const p4_hal_t *hal, const wro_controller_config_t *cfg)
{
    p4_runtime_init(&m->rt, hal, cfg);
}

void lap_mission_step(lap_mission_t *m) { p4_runtime_step(&m->rt); }

bool lap_mission_holding(lap_mission_t *m) { return wro_controller_holding(&m->rt.controller); }

bool lap_mission_done(const lap_mission_t *m) { return m->rt.controller.phase == WRO_PHASE_DONE; }
