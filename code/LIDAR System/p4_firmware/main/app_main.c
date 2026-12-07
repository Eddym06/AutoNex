/* Prueba-1: Firmware minimo de prueba para ESP32-P4 usando SOLO:
 *   - LiDAR (hw_lidar.c)
 *   - Servo SCS0009 (hw_steering.c, TX=21, RX=20, IZQ=349, CENTRO=380, DER=408)
 *   - Driver del motor DRV8871 (hw_motors.c)
 *
 * Comportamiento: avanza en una habitacion esquivando obstaculos a 20 cm
 * tanto de frente como a los lados. Si el frente se cierra demasiado (< 15 cm
 * o ambos lados bloqueados), retrocede brevemente girando para salir.
 */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "hw_lidar.h"
#include "hw_motors.h"
#include "hw_steering.h"
#include "wro_config.h"

static const char *TAG = "prueba1";

/* Parametros de esquiva (cm, grados, cm/s) */
#define MIN_VALID_CM        6.0f    /* ignora rebotes propios del chasis */
#define MAX_VALID_CM      600.0f
#define AVOID_DIST_CM      20.0f    /* distancia objetivo de esquiva (frente y lados) */
#define FRONT_REACT_CM     38.0f    /* empieza a girar antes de llegar a 20 cm */
#define SIDE_REACT_CM      26.0f    /* empieza a separarse de paredes/objetos laterales */
#define REVERSE_TRIG_CM    15.0f    /* si queda muy cerca al frente, maniobra corta en reversa */
#define REAR_CLEAR_CM      15.0f    /* margen minimo trasero al retroceder */

#define CRUISE_SPEED_CM_S  38.0f
#define AVOID_SPEED_CM_S   28.0f
#define REVERSE_SPEED_CM_S -32.0f

#define MAX_STEER_DEG      25.0f    /* mapeado a 349 (izq) .. 380 (centro) .. 408 (der) */
#define STARTUP_DELAY_MS   2000u    /* pausa inicial tras arrancar antes de mover el motor */
#define LIDAR_WATCHDOG_US  450000ULL
#define REVERSE_DURATION_US 550000ULL

typedef struct {
    float front_cm;
    float front_left_cm;
    float front_right_cm;
    float left_cm;
    float right_cm;
    float rear_cm;
} sector_dist_t;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void init_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

/* Calcula la distancia minima por sectores en el marco del robot:
 * 0 deg = frente, positivo = derecha, negativo = izquierda. */
static void analyze_scan(const local_lidar_point_t *pts, size_t n, sector_dist_t *out)
{
    out->front_cm = 999.0f;
    out->front_left_cm = 999.0f;
    out->front_right_cm = 999.0f;
    out->left_cm = 999.0f;
    out->right_cm = 999.0f;
    out->rear_cm = 999.0f;

    for (size_t i = 0; i < n; ++i) {
        if (!pts[i].valid) continue;
        const float d = pts[i].distance_cm;
        if (d < MIN_VALID_CM || d > MAX_VALID_CM) continue;

        const float a = pts[i].angle_deg;
        if (a >= -28.0f && a <= 28.0f) {
            if (d < out->front_cm) out->front_cm = d;
        }
        if (a >= -65.0f && a < -12.0f) {
            if (d < out->front_left_cm) out->front_left_cm = d;
        }
        if (a > 12.0f && a <= 65.0f) {
            if (d < out->front_right_cm) out->front_right_cm = d;
        }
        if (a >= -110.0f && a < -28.0f) {
            if (d < out->left_cm) out->left_cm = d;
        }
        if (a > 28.0f && a <= 110.0f) {
            if (d < out->right_cm) out->right_cm = d;
        }
        if (fabsf(a) > 135.0f) {
            if (d < out->rear_cm) out->rear_cm = d;
        }
    }
}

/* Calcula repulsion lateral: positiva empuja a la derecha, negativa a la izquierda. */
static float side_avoid_deg(float d_left, float d_right)
{
    float rep_left = 0.0f;
    float rep_right = 0.0f;
    if (d_left < SIDE_REACT_CM) {
        rep_left = clampf((SIDE_REACT_CM - d_left) / (SIDE_REACT_CM - 12.0f), 0.0f, 1.0f);
    }
    if (d_right < SIDE_REACT_CM) {
        rep_right = clampf((SIDE_REACT_CM - d_right) / (SIDE_REACT_CM - 12.0f), 0.0f, 1.0f);
    }
    return (rep_left - rep_right) * MAX_STEER_DEG;
}

void app_main(void)
{
    hw_motors_safe_boot();
    init_nvs();

    hw_motors_init();
    const bool steer_ok = hw_steering_init();
    hw_lidar_init();

    ESP_LOGI(TAG, "Prueba-1 iniciada: servo=%s (TX=%d RX=%d IZQ=%d CEN=%d DER=%d), LiDAR RX=%d, motores=%s",
             steer_ok ? "OK" : "ERROR",
             CONFIG_WRO_SERVO_TX_GPIO, CONFIG_WRO_SERVO_RX_GPIO,
             CONFIG_WRO_SERVO_LEFT_POS, CONFIG_WRO_SERVO_CENTER_POS, CONFIG_WRO_SERVO_RIGHT_POS,
             CONFIG_WRO_LIDAR_RX_GPIO,
             CONFIG_WRO_MOTORS_ENABLED ? "ON" : "OFF");

    hw_steering_set(0.0f);
    hw_motors_stop();

    static local_lidar_point_t scan_pts[LOCAL_MAP_MAX_POINTS];
    const uint64_t boot_us = (uint64_t)esp_timer_get_time();
    uint64_t last_scan_us = 0;
    uint64_t last_log_us = 0;
    uint64_t reverse_until_us = 0;
    float reverse_steer_deg = 0.0f;
    uint32_t valid_scans = 0;

    for (;;) {
        size_t n = 0;
        uint64_t scan_t_us = 0;
        const uint64_t now_us = (uint64_t)esp_timer_get_time();

        if (hw_lidar_poll_scan(NULL, scan_pts, LOCAL_MAP_MAX_POINTS, &n, &scan_t_us)) {
            last_scan_us = now_us;
            ++valid_scans;

            sector_dist_t sec;
            analyze_scan(scan_pts, n, &sec);

            const bool armed = hw_steering_ready() && valid_scans >= 3 &&
                               (now_us - boot_us) >= (uint64_t)STARTUP_DELAY_MS * 1000ULL;

            float cmd_steer = 0.0f;
            float cmd_speed = 0.0f;

            if (armed) {
                const float left_space = sec.front_left_cm + sec.left_cm;
                const float right_space = sec.front_right_cm + sec.right_cm;
                const float escape_sign = (right_space >= left_space) ? 1.0f : -1.0f;

                if (reverse_until_us > now_us) {
                    if (sec.rear_cm < REAR_CLEAR_CM) {
                        reverse_until_us = 0;
                        cmd_steer = escape_sign * MAX_STEER_DEG;
                        cmd_speed = AVOID_SPEED_CM_S;
                    } else {
                        cmd_steer = reverse_steer_deg;
                        cmd_speed = REVERSE_SPEED_CM_S;
                    }
                } else if (sec.front_cm <= REVERSE_TRIG_CM ||
                           (sec.front_cm <= AVOID_DIST_CM && sec.left_cm < 22.0f && sec.right_cm < 22.0f)) {
                    reverse_until_us = now_us + REVERSE_DURATION_US;
                    reverse_steer_deg = -escape_sign * MAX_STEER_DEG;
                    cmd_steer = reverse_steer_deg;
                    cmd_speed = REVERSE_SPEED_CM_S;
                } else if (sec.front_cm <= AVOID_DIST_CM) {
                    cmd_steer = escape_sign * MAX_STEER_DEG;
                    cmd_speed = AVOID_SPEED_CM_S;
                } else if (sec.front_cm < FRONT_REACT_CM) {
                    const float urg = clampf((FRONT_REACT_CM - sec.front_cm) / (FRONT_REACT_CM - AVOID_DIST_CM), 0.25f, 1.0f);
                    cmd_steer = clampf(escape_sign * urg * MAX_STEER_DEG + 0.5f * side_avoid_deg(sec.left_cm, sec.right_cm),
                                       -MAX_STEER_DEG, MAX_STEER_DEG);
                    cmd_speed = AVOID_SPEED_CM_S;
                } else {
                    cmd_steer = side_avoid_deg(sec.left_cm, sec.right_cm);
                    const bool side_close = (sec.left_cm <= AVOID_DIST_CM || sec.right_cm <= AVOID_DIST_CM);
                    cmd_speed = side_close ? AVOID_SPEED_CM_S : CRUISE_SPEED_CM_S;
                }

                hw_steering_set(cmd_steer);
                hw_motors_drive(cmd_speed, 0.0f);
            } else {
                hw_steering_set(0.0f);
                hw_motors_stop();
            }

            if (now_us - last_log_us >= 500000ULL) {
                last_log_us = now_us;
                ESP_LOGI(TAG, "armed=%d | frente=%.0f izq=%.0f der=%.0f atras=%.0f cm | steer=%.1f deg v=%.0f cm/s",
                         armed, sec.front_cm, sec.left_cm, sec.right_cm, sec.rear_cm, cmd_steer, cmd_speed);
            }
        }

        if (last_scan_us != 0 && (now_us - last_scan_us) > LIDAR_WATCHDOG_US) {
            hw_motors_stop();
            hw_steering_set(0.0f);
            if (now_us - last_log_us >= 1000000ULL) {
                last_log_us = now_us;
                ESP_LOGW(TAG, "Sin datos del LiDAR (>450 ms): motor parado");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
