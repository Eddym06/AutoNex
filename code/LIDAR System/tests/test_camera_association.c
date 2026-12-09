/* Asociacion camara -> LiDAR con la camara real (45 grados de campo):
 *  - con la distancia por el pie (marca GROUND, fiable) una deteccion NO se ancla al pilar de detras;
 *  - un letrero cortado por el borde de la imagen (marca CLIPPED: el centro de la caja queda hacia dentro) se ancla a su pilar real;
 *  - dos colores no se quedan anclados al mismo pilar.
 *   gcc -std=c99 -I main tests/test_camera_association.c main/local_obstacle_map.c -lm */
#include "local_obstacle_map.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define RAD_TO_DEG 57.29577951308232f

static local_planner_config_t cfg;
static local_lidar_point_t pts[LOCAL_MAP_MAX_POINTS];
static size_t n;

/* Pilar de 5 cm (cara frontal) en (x derecha, f adelante) respecto al eje trasero. */
static void pillar(float x, float f)
{
    for (float dx = -2.5f; dx <= 2.5f; dx += 0.5f) {
        const float px = x + dx, pf = f - 2.5f - cfg.lidar_forward_cm;
        pts[n++] = (local_lidar_point_t){.angle_deg = atan2f(px, pf) * RAD_TO_DEG, .distance_cm = hypotf(px, pf), .valid = true};
    }
}

/* Lo que diria la camara de un pilar en (x, f): rumbo y alcance desde la lente. */
static local_camera_object_t seen(float x, float f, uint8_t color, uint8_t flags, float bearing_bias, float range_scale)
{
    const float cf = f - 2.5f - cfg.camera_forward_cm;
    return (local_camera_object_t){.bearing_deg = atan2f(x, cf) * RAD_TO_DEG + bearing_bias,
                                   .distance_cm = hypotf(x, cf) * range_scale, .color = color, .valid = true, .flags = flags};
}

static local_obstacle_map_t map;

int main(void)
{
    local_planner_config_default(&cfg);
    /* 1. Distancia por el pie: un verde cercano no se ancla al rojo de detras aunque el rumbo caiga cerca. */
    n = 0; pillar(0.0f, 90.0f); pillar(18.0f, 60.0f);
    local_camera_object_t cam = seen(18.0f, 60.0f, 2, 0x02u, -14.0f, 1.0f);   /* rumbo muy desviado hacia el rojo */
    local_obstacle_map_update_cfg(&map, &cfg, pts, n, 1000000, &cam, 1, 1000000, NULL);
    assert(map.colored_count == 1);
    assert(!(map.colored[0].confirmed && map.colored[0].forward_cm > 75.0f));   /* nunca el pilar de detras */
    /* 2. Cortado por el borde: el centro de la caja esta 6 grados hacia dentro; se ancla a su pilar. */
    n = 0; pillar(30.0f, 70.0f);
    cam = seen(30.0f, 70.0f, 1, 0x01u | 0x02u, -6.0f - cfg.assoc_bearing_tol_deg, 1.0f);
    local_obstacle_map_update_cfg(&map, &cfg, pts, n, 1000000, &cam, 1, 1000000, NULL);
    assert(map.colored_count == 1 && map.colored[0].confirmed && fabsf(map.colored[0].x_cm - 30.0f) < 4.0f);
    /* Sin la marca de cortado, ese desvio no se acepta. */
    cam.flags = 0x02u;
    local_obstacle_map_update_cfg(&map, &cfg, pts, n, 1000000, &cam, 1, 1000000, NULL);
    assert(map.colored_count == 1 && !map.colored[0].confirmed);
    /* 3. Dos colores sobre el mismo pilar: se queda el que mejor casa. */
    n = 0; pillar(0.0f, 80.0f);
    local_camera_object_t two[2] = {seen(0.0f, 80.0f, 1, 0x02u, 0.0f, 1.0f), seen(0.0f, 80.0f, 2, 0x00u, 4.0f, 1.3f)};
    local_obstacle_map_update_cfg(&map, &cfg, pts, n, 1000000, two, 2, 1000000, NULL);
    assert(map.colored_count == 2);
    assert(map.colored[0].confirmed && map.colored[0].color == 1 && !map.colored[1].confirmed);
    puts("PASS: asociacion camara-LiDAR (pie fiable no salta al pilar de detras, caja cortada en el borde, un color por pilar)");
    return 0;
}
