#include "lap_mission.h"

#include <math.h>

void lap_mission_config(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg)
{
    wro_controller_config_default(cfg);
    cfg->laps = LAP_MISSION_LAPS;
    /* IT: planifica trayectoria y velocidad tras la primera vuelta. El plan lo calcula otra tarea. */
    cfg->it_enabled = true;
    cfg->it_external_worker = true;
    cfg->it.v_max_cm_s = 125.0f;        /* cerca del tope real del motor */
    /* Rampas: en la corrida real la orden saltaba de 40 a 125 cm/s en 0,2 s y bajaba de 125 a 75 en un barrido; el eje trasero derrapaba al salir de la
     * curva y al frenar para la siguiente. Aceleracion y frenada limitadas en la orden y en el perfil del plan (valores iniciales, sin medir en el carro). */
    cfg->it_accel_cm_s2 = LAP_IT_ACCEL_CM_S2;
    cfg->it_decel_cm_s2 = LAP_IT_BRAKE_CM_S2;
    cfg->it.a_motor_cm_s2 = LAP_IT_ACCEL_CM_S2;
    cfg->it.a_brake_cm_s2 = LAP_IT_BRAKE_CM_S2;
    cfg->planner.speed_cm_s = 40.0f;    /* vuelta de mapa */
    cfg->parking_enabled = false;
    cfg->start_in_lot = false;
    cfg->turnaround_enabled = false;
    cfg->pivot_enabled = false;        /* Ackermann no gira sobre su eje */
    cfg->sidestep_enabled = false;
    cfg->peek_enabled = false;
    cfg->odometry_enabled = true;
    cfg->odom.wheel_diameter_cm = 6.5f;
    /* IT necesita la pose en el campo (3 x 3 m, carril de 1 m). Las esquinas se siguen decidiendo
     * por el LiDAR y el giroscopio aunque la localizacion falle. */
    cfg->arena_enabled = true;
    cfg->arena_signs_enabled = false;
    cfg->arena_gates_corners = false;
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
}

void lap_mission_init(lap_mission_t *m, const p4_hal_t *hal, const wro_controller_config_t *cfg)
{
    p4_runtime_init(&m->rt, hal, cfg);
}

void lap_mission_step(lap_mission_t *m) { p4_runtime_step(&m->rt); }

#define FIND_POSE_TRIES 5
#define CONTROLLER_GIVES_UP 40     /* tope de intentos del propio controlador (arena_step) */

bool lap_mission_holding(lap_mission_t *m)
{
    wro_controller_t *c = &m->rt.controller;
    if (c->phase != WRO_PHASE_RUN || !c->cfg.arena_enabled || c->arena.valid || c->corners_done > 0) return false;
    if (c->arena_tries < FIND_POSE_TRIES) return true;
    c->arena_tries = CONTROLLER_GIVES_UP;
    return false;
}

bool lap_mission_done(const lap_mission_t *m) { return m->rt.controller.phase == WRO_PHASE_DONE; }
