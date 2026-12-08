#include "lap_mission.h"

#include <math.h>

void lap_mission_config(wro_controller_config_t *cfg, float steer_left_deg, float steer_right_deg)
{
    wro_controller_config_default(cfg);
    cfg->laps = 1;
    cfg->parking_enabled = false;
    cfg->start_in_lot = false;
    cfg->turnaround_enabled = false;
    cfg->pivot_enabled = false;        /* Ackermann no gira sobre su eje */
    cfg->sidestep_enabled = false;
    cfg->peek_enabled = false;
    cfg->odometry_enabled = true;
    cfg->odom.wheel_diameter_cm = 6.5f;
    /* Sin suponer las medidas del campo: la pista puede no ser la reglamentaria. */
    cfg->arena_enabled = false;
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

bool lap_mission_done(const lap_mission_t *m) { return m->rt.controller.phase == WRO_PHASE_DONE; }
