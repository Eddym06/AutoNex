/* Modo autonomo y configuracion de competicion (orchestrator/lap_mission.c + wro_controller.c).
 *   gcc -std=c99 -I main -I orchestrator -I ../shared tests/test_auto_mode.c main/(todos los .c) orchestrator/wro_controller.c
 *       orchestrator/p4_runtime.c orchestrator/lap_mission.c ../shared/config_fields.c ../shared/sensor_table_protocol.c -lm
 * Comprueba:
 *  - la configuracion de competicion: autonomo por defecto, ToF y rampas puestos, y los cuatro modos manuales;
 *  - que en reposo el robot reconoce el cajon (pared exterior pegada y un tope en linea) y arranca saliendo de el;
 *  - que en el carril (paredes lejos) arranca a dar vueltas y no aparca salvo que vea el cajon;
 *  - que basta UN tope (el otro puede quedar tapado por el filtro de la carroceria). */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lap_mission.h"

#define DEG 0.01745329251994329577f

static size_t n_pts;
static local_lidar_point_t pts[LOCAL_MAP_MAX_POINTS];

static void add_xy(float x_right, float f_fwd)
{
    if (n_pts >= LOCAL_MAP_MAX_POINTS) return;
    local_lidar_point_t *p = &pts[n_pts++];
    memset(p, 0, sizeof(*p));
    p->angle_deg = atan2f(x_right, f_fwd) / DEG;
    p->distance_cm = hypotf(x_right, f_fwd);
    p->valid = true;
}

/* Barrido en el marco del LiDAR. side_cm: pared a la derecha a esa distancia (a lo largo de -40..+60 cm); front/rear: tope en linea
 * (de la pared hacia el carril, 20 cm) a esa distancia del LiDAR (0 = sin tope); far: paredes del otro lado a 80 cm. */
static void scan(float side_cm, float front_cm, float rear_cm)
{
    n_pts = 0;
    for (float f = -60.0f; f <= 80.0f; f += 2.0f) add_xy(side_cm, f);
    for (float f = -150.0f; f <= 150.0f; f += 3.0f) add_xy(-80.0f, f);
    for (float x = -80.0f; x <= side_cm; x += 3.0f) { add_xy(x, 200.0f); add_xy(x, -200.0f); }
    if (front_cm > 0.0f) for (float x = side_cm - 20.0f; x <= side_cm; x += 1.0f) add_xy(x, front_cm);
    if (rear_cm > 0.0f) for (float x = side_cm - 20.0f; x <= side_cm; x += 1.0f) add_xy(x, -rear_cm);
}

static wro_controller_t ctl;

static wro_phase_t start_after(const wro_controller_config_t *cfg, float side, float front, float rear)
{
    wro_controller_init(&ctl, cfg);
    wro_command_t out;
    uint64_t t = 1000000u;
    for (int i = 0; i < 10; ++i) {
        wro_controller_imu(&ctl, t, 0.0f, NAN);
        scan(side, front, rear);
        wro_controller_scan(&ctl, pts, n_pts, t, &out);
        t += 100000u;
    }
    wro_controller_start(&ctl, t);
    return ctl.phase;
}

int main(void)
{
    wro_controller_config_t cfg;
    /* Configuracion de competicion. */
    lap_mission_config(&cfg, 32.0f, 34.0f);
    assert(cfg.auto_mode && cfg.tof_enabled && cfg.it_enabled && cfg.park_ackermann && !cfg.pivot_enabled);
    assert(cfg.it_accel_cm_s2 == LAP_IT_ACCEL_CM_S2 && cfg.it_decel_cm_s2 == LAP_IT_BRAKE_CM_S2 && cfg.cmd_accel_cm_s2 == LAP_IT_ACCEL_CM_S2);
    assert(cfg.planner.steer_hard_deg <= 32.0f && !cfg.park_exact_moves);
    assert(fabsf(cfg.planner.chassis_length_cm - 28.5f) < 1e-3f && fabsf(cfg.planner.chassis_rear_cm - 6.3f) < 1e-3f);
    for (int m = 1; m <= 4; ++m) {
        wro_controller_config_t k;
        lap_mission_config_mode(&k, 32.0f, 34.0f, (mission_mode_t)m);
        assert(!k.auto_mode);
        assert(k.parking_enabled == (m == MISSION_OBSTACLES_PARK || m == MISSION_LOT_TO_LOT));
        assert(k.start_in_lot == (m == MISSION_LOT_TO_LOT));
    }
    /* El texto de configuracion lleva los campos nuevos (el simulador y la pagina los leen y escriben). */
    static char text[16384];
    assert(wro_controller_config_format(&cfg, text, sizeof(text)) > 0);
    assert(strstr(text, "auto_mode") && strstr(text, "tof_enabled") && strstr(text, "cmd_accel_cm_s2") && strstr(text, "tof_confirm_cm"));

    /* Dentro del cajon: pared a 12 cm, topes a 30 cm delante y 13 detras -> sale del cajon y aparcara al final. */
    assert(start_after(&cfg, 12.0f, 30.0f, 13.0f) == WRO_PHASE_PARK_EXIT);
    assert(ctl.auto_in_lot && ctl.cfg.start_in_lot && ctl.cfg.parking_enabled && ctl.auto_run == WRO_RUN_LOT_TO_LOT);
    /* Con un solo tope visible (el carro pegado al otro) tambien. */
    assert(start_after(&cfg, 12.0f, 0.0f, 13.0f) == WRO_PHASE_PARK_EXIT);
    assert(start_after(&cfg, 12.0f, 30.0f, 0.0f) == WRO_PHASE_PARK_EXIT);
    /* En el carril: paredes lejos, nada delante ni detras -> vueltas, sin aparcar mientras no vea el cajon. */
    assert(start_after(&cfg, 45.0f, 0.0f, 0.0f) == WRO_PHASE_RUN);
    assert(!ctl.auto_in_lot && !ctl.cfg.parking_enabled && ctl.auto_run == WRO_RUN_UNKNOWN);
    /* Pared cerca pero sin topes (salida pegada a la pared) -> carril. */
    assert(start_after(&cfg, 12.0f, 0.0f, 0.0f) == WRO_PHASE_RUN);
    /* Un objeto delante pero la pared lejos (un letrero delante de la salida) -> carril. */
    assert(start_after(&cfg, 45.0f, 30.0f, 0.0f) == WRO_PHASE_RUN);
    /* Modo manual: manda la configuracion aunque el barrido parezca el cajon. */
    lap_mission_config_mode(&cfg, 32.0f, 34.0f, MISSION_OPEN);
    assert(start_after(&cfg, 12.0f, 30.0f, 13.0f) == WRO_PHASE_RUN && !ctl.cfg.parking_enabled);
    lap_mission_config_mode(&cfg, 32.0f, 34.0f, MISSION_LOT_TO_LOT);
    assert(start_after(&cfg, 45.0f, 0.0f, 0.0f) == WRO_PHASE_PARK_EXIT);
    puts("PASS: modo autonomo (cajon o carril al arrancar, un solo tope basta) y configuracion de competicion con sus cuatro modos manuales");
    return 0;
}
