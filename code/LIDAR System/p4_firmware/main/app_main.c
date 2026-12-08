/* Prueba-1: Firmware minimo de prueba para ESP32-P4 usando SOLO:
 *   - LiDAR (hw_lidar.c)
 *   - Servo SCS0009 (hw_steering.c, TX=21, RX=20, IZQ=349, CENTRO=380, DER=408)
 *   - Driver del motor DRV8871 (hw_motors.c)
 *
 * Comportamiento: avanza en una habitacion esquivando obstaculos a 20 cm
 * tanto de frente como a los lados. Si el frente se cierra demasiado (< 15 cm
 * o ambos lados bloqueados), retrocede brevemente girando para salir.
 *
 * Bring-up 7 dic: arranque por pulsador START en GPIO48 y patada de motor.
 * El motor de este chasis no vence la friccion a duty bajo: al pasar de parado
 * a marcha se aplica 100 % durante KICK_MS y despues la velocidad pedida.
 */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "axle_encoder.h"
#include "hw_encoders.h"
#include "hw_imu.h"
#include "hw_lidar.h"
#include "hw_motors.h"
#include "hw_steering.h"
#include "hw_tof.h"
#include "remote_link.h"
#include "wro_config.h"

static const char *TAG = "prueba1";

/* Parametros de esquiva (cm, grados, cm/s). Con el motor a ~1.25 m/s hay que
 * reaccionar muy antes y, si el frente se cierra, meter reversa: el chasis
 * necesita ~50 cm para girar 25 grados (el servo esta calibrado a +/-25). */
#define MIN_VALID_CM        6.0f    /* ignora rebotes propios del chasis */
#define MAX_VALID_CM      600.0f
#define AVOID_DIST_CM      60.0f    /* distancia objetivo de esquiva (frente y lados) */
#define FRONT_REACT_CM    120.0f    /* empieza a girar 1.2 m antes */
#define SIDE_REACT_CM      45.0f    /* empieza a separarse de paredes/objetos laterales */
#define REVERSE_TRIG_CM    45.0f    /* a menos de 45 cm al frente, mete reversa */
#define REAR_CLEAR_CM      20.0f    /* margen minimo trasero al retroceder */

/* Distancia del centro del LiDAR a cada borde del carro (cm), medida el 7 dic en los cuatro
 * lados con objetos a 12,7 cm del borde del chasis (25,8 x 11,8 cm). */
#define LIDAR_TO_FRONT_CM  22.8f
#define LIDAR_TO_RIGHT_CM   5.2f
#define LIDAR_TO_LEFT_CM    6.6f
#define LIDAR_TO_REAR_CM    3.0f
#define BODY_MARGIN_CM      1.0f    /* pegado al borde = piezas del propio carro */

/* Velocidades de bring-up: el motor de este chasis no se sostiene por debajo
 * de ~80 % de duty (probo 37 % y 59 %: se clava). Se deja casi a plena marcha. */
#define CRUISE_SPEED_CM_S  125.0f
#define AVOID_SPEED_CM_S   115.0f
#define REVERSE_SPEED_CM_S -115.0f
#define KICK_SPEED_CM_S   135.0f    /* 100 % de WRO_MOTOR_MAX_CM_S */
#define KICK_MS            300u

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

/* Cuanto del rayo del LiDAR queda dentro del propio carro, segun el angulo. */
static float body_edge_cm(float angle_deg)
{
    const float a = angle_deg * (float)M_PI / 180.0f;
    const float f = cosf(a), r = sinf(a);
    const float t_long = fabsf(f) > 1e-3f ? (f > 0.0f ? LIDAR_TO_FRONT_CM : LIDAR_TO_REAR_CM) / fabsf(f) : 1e6f;
    const float t_lat = fabsf(r) > 1e-3f ? (r > 0.0f ? LIDAR_TO_RIGHT_CM : LIDAR_TO_LEFT_CM) / fabsf(r) : 1e6f;
    return fminf(t_long, t_lat);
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
        const float raw_cm = pts[i].distance_cm;
        if (raw_cm < MIN_VALID_CM || raw_cm > MAX_VALID_CM) continue;

        const float a = pts[i].angle_deg;
        /* Distancia libre desde el borde del carro; lo que cae dentro es el propio carro. */
        const float d = raw_cm - body_edge_cm(a);
        if (d <= BODY_MARGIN_CM) continue;
        /* Pieza fina fija del carro en el borde izquierdo (~11 cm a -39 grados). */
        if (a >= -45.0f && a <= -33.0f && raw_cm <= 12.5f) continue;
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

/* Pulsador START (GPIO48 a GND, pull-up interno). Devuelve true una sola vez
 * por flanco de bajada ya debounced (~20 ms). */
static void start_button_init(void)
{
    if (CONFIG_WRO_START_GPIO < 0) return;
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << (CONFIG_WRO_START_GPIO & 63),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
}

static bool start_button_event(void)
{
    if (CONFIG_WRO_START_GPIO < 0) return false;
    static bool candidate_down;
    static bool stable_down;
    static int candidate_count;
    const bool down = gpio_get_level((gpio_num_t)CONFIG_WRO_START_GPIO) == 0;
    if (down != candidate_down) {
        candidate_down = down;
        candidate_count = 0;
    } else if (candidate_count < 10) {
        ++candidate_count;
    }
    if (candidate_count >= 4 && candidate_down != stable_down) {
        stable_down = candidate_down;
        return candidate_down;
    }
    return false;
}

static void log_reset_reason(void)
{
    const esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, "reset_reason=%d (%s)", (int)rr,
             rr == ESP_RST_POWERON ? "POWERON" : rr == ESP_RST_SW ? "SW" :
             rr == ESP_RST_PANIC ? "PANIC" : rr == ESP_RST_INT_WDT ? "INT_WDT" :
             rr == ESP_RST_TASK_WDT ? "TASK_WDT" : rr == ESP_RST_WDT ? "WDT" :
             rr == ESP_RST_BROWNOUT ? "BROWNOUT" : rr == ESP_RST_USB ? "USB" :
             rr == ESP_RST_JTAG ? "JTAG" : rr == ESP_RST_PWR_GLITCH ? "PWR_GLITCH" :
             rr == ESP_RST_CPU_LOCKUP ? "CPU_LOCKUP" : "OTRO");
}

/* ---- Mando manual desde la pagina (Web Serial): "M <-100..100>" / "S" ---- */
static volatile float s_manual_pct;
static volatile int64_t s_manual_us;

static void manual_rx_task(void *arg)
{
    (void)arg;
    /* El driver de USB-Serial-JTAG es el camino que usa el banco del repo.
     * Con la consola en USB, normalmente ya esta instalado. */
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        if (usb_serial_jtag_driver_install(&cfg) != ESP_OK)
            ESP_LOGE(TAG, "no se pudo instalar el driver USB-Serial-JTAG");
    }
    ESP_LOGI(TAG, "mandos M/S por USB listos (driver=%d)", usb_serial_jtag_is_driver_installed());

    char line[32];
    int n = 0;
    for (;;) {
        uint8_t b;
        if (usb_serial_jtag_read_bytes(&b, 1, pdMS_TO_TICKS(100)) != 1) continue;
        if (b == '\n' || b == '\r') {
            if (n == 0) continue;
            line[n] = 0;
            n = 0;
            if (line[0] == 'M' || line[0] == 'm') {
                float v = strtof(line + 1, NULL);
                if (v > 100.0f) v = 100.0f;
                if (v < -100.0f) v = -100.0f;
                s_manual_pct = v;
                s_manual_us = esp_timer_get_time();
                ESP_LOGI(TAG, "manual M %.0f", (double)v);
            } else if (line[0] == 'S' || line[0] == 's') {
                s_manual_pct = 0.0f;
                s_manual_us = esp_timer_get_time();
                ESP_LOGI(TAG, "manual S");
            }
        } else if (n < (int)sizeof(line) - 1) {
            line[n++] = (char)b;
        }
    }
}

void app_main(void)
{
    log_reset_reason();
    hw_motors_safe_boot();
    init_nvs();
    remote_link_start();

    hw_motors_init();
    const bool steer_ok = hw_steering_init();
    hw_lidar_init();
    hw_encoders_init();
    hw_imu_init();
    hw_tof_init();
    start_button_init();
    xTaskCreate(manual_rx_task, "manual_rx", 3072, NULL, 2, NULL);

    ESP_LOGI(TAG, "Prueba-1 iniciada: servo=%s (TX=%d RX=%d IZQ=%d CEN=%d DER=%d), LiDAR RX=%d, boton START=%d, motores=%s",
             steer_ok ? "OK" : "ERROR",
             CONFIG_WRO_SERVO_TX_GPIO, CONFIG_WRO_SERVO_RX_GPIO,
             CONFIG_WRO_SERVO_LEFT_POS, CONFIG_WRO_SERVO_CENTER_POS, CONFIG_WRO_SERVO_RIGHT_POS,
             CONFIG_WRO_LIDAR_RX_GPIO, CONFIG_WRO_START_GPIO,
             CONFIG_WRO_MOTORS_ENABLED ? "ON" : "OFF");
    ESP_LOGI(TAG, "Parado: pulsa START (GPIO%d) para arrancar", CONFIG_WRO_START_GPIO);

    hw_steering_set(0.0f);
    hw_motors_stop();

    static local_lidar_point_t scan_pts[LOCAL_MAP_MAX_POINTS];
    uint64_t last_scan_us = 0;
    uint64_t last_log_us = 0;
    uint64_t reverse_until_us = 0;
    uint64_t last_steer_retry_us = (uint64_t)esp_timer_get_time();
    uint64_t kick_until_us = 0;
    uint64_t run_start_us = last_steer_retry_us;
    float reverse_steer_deg = 0.0f;
    float prev_speed_cm_s = 0.0f;
    uint32_t valid_scans = 0;
    bool running = false;
    bool was_manual = false;
    uint64_t last_t_us = 0;
    uint64_t prev_counts_us = last_steer_retry_us;
    int32_t prev_counts = 0;
    float prev_dist_mm = 0.0f;

    for (;;) {
        size_t n = 0;
        uint64_t scan_t_us = 0;
        const uint64_t now_us = (uint64_t)esp_timer_get_time();

        /* Mando manual desde la pagina: 5 s de gracia; sin orden (600 ms) se para. */
        const bool manual = s_manual_us != 0 && (now_us - s_manual_us) < 5000000ULL;
        if (manual) {
            if ((now_us - s_manual_us) > 600000ULL) hw_motors_raw(0.0f);
            else {
                hw_motors_raw(0.01f * s_manual_pct);
                const int d = (s_manual_pct > 0) - (s_manual_pct < 0);
                hw_encoders_set_direction(d, d);
            }
        } else if (was_manual) {
            hw_motors_raw(0.0f);
            hw_motors_raw_end();
        }
        was_manual = manual;

        /* Muestreo del MPU-6050: el driver necesita que se le llame. */
        float imu_dps_now = 0.0f;
        uint64_t imu_t_us = 0;
        /* Rumbo acumulado desde el arranque (horario positivo), para $T. */
        static float yaw_deg = 0.0f;
        static uint64_t yaw_prev_us = 0;
        /* Quieto = motor sin orden y encoder sin cambiar: ahi se re-mide el sesgo del giroscopio. */
        static int32_t still_counts = 0;
        int32_t counts_now = 0;
        const bool enc_now = hw_encoders_counts(&counts_now);
        hw_imu_set_still(enc_now && counts_now == still_counts && !manual && fabsf(prev_speed_cm_s) < 0.5f);
        still_counts = counts_now;
        if (hw_imu_poll_gyro(NULL, &imu_dps_now, &imu_t_us)) {
            if (yaw_prev_us) yaw_deg += imu_dps_now * (float)(imu_t_us - yaw_prev_us) * 1e-6f;
            yaw_prev_us = imu_t_us;
        }

        hw_tof_poll();

        /* Mientras llega un firmware nuevo, todo parado. */
        if (remote_link_ota_busy()) {
            running = false;
            hw_motors_stop();
            hw_steering_set(0.0f);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        /* $T: telemetria para la pagina (10 Hz). */
        if (now_us - last_t_us >= 100000ULL) {
            last_t_us = now_us;
            int32_t counts = 0;
            const bool enc_ok = hw_encoders_counts(&counts);
            const float dt = (float)(now_us - prev_counts_us) * 1e-6f;
            const float cps = dt > 0.0f ? (float)(counts - prev_counts) / dt : 0.0f;
            prev_counts = counts;
            prev_counts_us = now_us;
            uint32_t pk = 0, chk = 0, rev = 0, lid_pts = 0, drop = 0;
            hw_lidar_stats(&pk, &chk, &rev, &lid_pts, &drop);
            uint32_t imu_n = 0, imu_err = 0;
            float imu_dps = 0.0f;
            hw_imu_stats(&imu_n, &imu_dps, &imu_err);
            float acc[3] = {0.0f, 0.0f, 0.0f};
            const bool acc_ok = hw_imu_accel(acc);
            uint16_t tof_mm = 0;
            const bool tof_ok = hw_tof_distance_mm(&tof_mm);
            const float cmd_pct = manual ? s_manual_pct : (prev_speed_cm_s * 100.0f / KICK_SPEED_CM_S);
            /* Escala del repo: cuentas del reductor, 18:35 y rueda de 65 mm. counts ya trae el signo. */
            const float deg = axle_encoder_degrees(counts, (float)hw_encoders_counts_per_rev(),
                                                   (float)CONFIG_WRO_MOTOR_GEAR_TEETH,
                                                   (float)CONFIG_WRO_DIFF_GEAR_TEETH,
                                                   1);
            const float dist_mm = (float)M_PI * (float)CONFIG_WRO_WHEEL_DIAMETER_MM * deg / 360.0f;
            const float speed_cm_s = (dt > 0.0f) ? (dist_mm - prev_dist_mm) / dt / 10.0f : 0.0f;
            prev_dist_mm = dist_mm;
            static char tline[512];
            const int tn = snprintf(tline, sizeof(tline), "$T {\"t\":%lld,\"enc_ok\":%d,\"enc\":%ld,\"cps\":%.1f,\"deg\":%.1f,\"dist_mm\":%.1f,"
                   "\"speed_cm_s\":%.1f,\"cmd\":%.0f,"
                   "\"imu_n\":%lu,\"imu_err\":%lu,\"dps\":%.2f,\"acc_ok\":%d,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
                   "\"tof_ok\":%d,\"tof_mm\":%u,\"yaw\":%.1f,\"bias\":%.3f,"
                   "\"lid_raw\":0,\"lid_pk\":%lu,\"lid_chk\":%lu,\"lid_rev\":%lu,\"lid_pts\":%lu}\n",
                   (long long)(now_us / 1000), enc_ok ? 1 : 0, (long)counts, (double)cps,
                   (double)deg, (double)dist_mm, (double)speed_cm_s, (double)cmd_pct,
                   (unsigned long)imu_n, (unsigned long)imu_err, (double)imu_dps, acc_ok ? 1 : 0,
                   (double)acc[0], (double)acc[1], (double)acc[2],
                   tof_ok ? 1 : 0, (unsigned)tof_mm, (double)yaw_deg, (double)hw_imu_bias_dps(),
                   (unsigned long)pk, (unsigned long)chk, (unsigned long)rev, (unsigned long)lid_pts);
            fputs(tline, stdout);
            if (tn > 0 && tn < (int)sizeof(tline)) remote_link_write(tline, (size_t)tn);
        }

        /* El servo puede alimentarse de la bateria: si al arrancar no responde,
         * se reintenta cada 2 s para que conecte sin reiniciar la placa. */
        if (!hw_steering_ready() && (now_us - last_steer_retry_us) >= 2000000ULL) {
            last_steer_retry_us = now_us;
            if (hw_steering_init()) ESP_LOGI(TAG, "servo SCS0009 listo tras reintento");
        }

        if (start_button_event()) {
            running = !running;
            reverse_until_us = 0;
            kick_until_us = 0;
            prev_speed_cm_s = 0.0f;
            if (running) {
                run_start_us = now_us;
                ESP_LOGI(TAG, "START pulsado: marcha%s", hw_steering_ready() ? "" : " (servo aun no listo)");
            } else {
                hw_motors_stop();
                hw_steering_set(0.0f);
                ESP_LOGW(TAG, "STOP pulsado: motores parados");
            }
        }

        if (hw_lidar_poll_scan(NULL, scan_pts, LOCAL_MAP_MAX_POINTS, &n, &scan_t_us)) {
            last_scan_us = now_us;
            ++valid_scans;

            /* $L: puntos del LiDAR para el radar/mapa de la pagina. */
            static char lline[2048];
            size_t ln = (size_t)snprintf(lline, sizeof(lline), "$L [");
            const size_t step = n > 120 ? (n / 120) : 1;
            bool first_pt = true;
            for (size_t i = 0; i < n; i += step) {
                if (!scan_pts[i].valid) continue;
                const float d = scan_pts[i].distance_cm;
                if (d < MIN_VALID_CM || d > MAX_VALID_CM) continue;
                if (ln + 24 >= sizeof(lline)) break;
                ln += (size_t)snprintf(lline + ln, sizeof(lline) - ln, first_pt ? "[%.1f,%.0f]" : ",[%.1f,%.0f]",
                                       (double)scan_pts[i].angle_deg, (double)d);
                first_pt = false;
            }
            ln += (size_t)snprintf(lline + ln, sizeof(lline) - ln, "]\n");
            fputs(lline, stdout);
            if (valid_scans % 5 == 0) remote_link_write(lline, ln);   /* a distancia, 1 de cada 5 barridos */

            sector_dist_t sec;
            analyze_scan(scan_pts, n, &sec);

            const bool armed = running && hw_steering_ready() && valid_scans >= 3 &&
                               (now_us - run_start_us) >= (uint64_t)STARTUP_DELAY_MS * 1000ULL;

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

                /* Patada de arranque: de parado a marcha, 100 % durante KICK_MS. */
                if (fabsf(prev_speed_cm_s) < 1.0f && fabsf(cmd_speed) >= 1.0f && kick_until_us == 0) {
                    kick_until_us = now_us + (uint64_t)KICK_MS * 1000ULL;
                    ESP_LOGI(TAG, "patada: %d cm/s durante %u ms", (int)KICK_SPEED_CM_S, (unsigned)KICK_MS);
                }
                if (kick_until_us > now_us) {
                    cmd_speed = (cmd_speed >= 0.0f) ? KICK_SPEED_CM_S : -KICK_SPEED_CM_S;
                }
                prev_speed_cm_s = cmd_speed;

                if (!manual) {
                    hw_steering_set(cmd_steer);
                    hw_motors_drive(cmd_speed, 0.0f);
                    const int d = (cmd_speed > 0.0f) - (cmd_speed < 0.0f);
                    hw_encoders_set_direction(d, d);
                }
            } else {
                prev_speed_cm_s = 0.0f;
                kick_until_us = 0;
                if (!manual) {
                    hw_steering_set(0.0f);
                    hw_motors_stop();
                }
            }

            if (now_us - last_log_us >= 500000ULL) {
                last_log_us = now_us;
                ESP_LOGI(TAG, "run=%d armed=%d | frente=%.0f izq=%.0f der=%.0f atras=%.0f cm | steer=%.1f deg v=%.0f cm/s",
                         running, armed, sec.front_cm, sec.left_cm, sec.right_cm, sec.rear_cm, cmd_steer, cmd_speed);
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
