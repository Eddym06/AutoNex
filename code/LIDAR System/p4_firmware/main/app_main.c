/* Prueba-1: vuelta libre de una sola vuelta con el controlador de la mision.
 *
 * START (GPIO48): a 1 s arranca, da LAP_MISSION_LAPS vueltas (la primera hace el mapa, despues manda
 * la trayectoria inteligente IT), se detiene en la recta de salida y queda a la espera. Pulsar START en marcha detiene el carro.
 * La logica esta en orchestrator/lap_mission.c + wro_controller.c (la misma del simulador);
 * aqui solo se conectan los sensores y actuadores de este chasis:
 *   - LiDAR: se descartan los rebotes del propio carro.
 *   - Motor: velocidad en lazo cerrado con el encoder (shared/speed_loop.h).
 *   - Paradas: sin LiDAR, sin servo, motor trabado o 150 s sin terminar. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "axle_encoder.h"
#include "hw_cam_log.h"
#include "hw_encoders.h"
#include "hw_imu.h"
#include "hw_lidar.h"
#include "hw_motors.h"
#include "hw_steering.h"
#include "hw_tof.h"
#include "lap_mission.h"
#include "remote_link.h"
#include "speed_loop.h"
#include "wro_config.h"

static const char *TAG = "prueba1";

#define MIN_VALID_CM        6.0f    /* ignora rebotes propios del chasis (solo $L) */
#define MAX_VALID_CM      600.0f

/* Distancia del centro del LiDAR a cada borde del carro (cm), medida el 7 dic en los cuatro
 * lados con objetos a 12,7 cm del borde del chasis (25,8 x 11,8 cm). */
#define LIDAR_TO_FRONT_CM  22.8f
#define LIDAR_TO_RIGHT_CM   5.2f
#define LIDAR_TO_LEFT_CM    6.6f
#define LIDAR_TO_REAR_CM    3.0f
#define BODY_MARGIN_CM      1.0f    /* pegado al borde = piezas del propio carro */

#define START_DELAY_US      1000000ULL   /* de START a la marcha: para quitar la mano */
#define LIDAR_WATCHDOG_US    450000ULL
#define SPEED_PERIOD_US       40000ULL   /* lazo de velocidad a 25 Hz */
#define LAP_TIMEOUT_US    150000000ULL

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

/* El controlador trata cualquier retorno cercano como obstaculo: los del propio carro se quitan. */
static void remove_body_returns(local_lidar_point_t *pts, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        const float a = pts[i].angle_deg, d = pts[i].distance_cm;
        const bool body = d - body_edge_cm(a) <= BODY_MARGIN_CM;
        const bool strut = a >= -45.0f && a <= -33.0f && d <= 12.5f;   /* pieza fija a ~11 cm, -39 grados */
        if (body || strut) pts[i].valid = false;
    }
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
    static bool first = true;
    const bool down = gpio_get_level((gpio_num_t)CONFIG_WRO_START_GPIO) == 0;
    if (first) {              /* ya cerrado al encender no es una pulsacion: no arrancar solo */
        first = false;
        candidate_down = stable_down = down;
        if (down) ESP_LOGW(TAG, "START ya esta cerrado al encender: sueltalo y pulsalo de nuevo");
    }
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
static volatile bool s_dry_request;   /* "G" por USB: mision en seco, sin motor ni volante */
static volatile bool s_dump_request, s_clear_request;   /* "D" descarga la grabadora, "C" la vacia */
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
            if (line[0] == 'D' || line[0] == 'd') {
                s_dump_request = true;
            } else if (line[0] == 'C' || line[0] == 'c') {
                s_clear_request = true;
            } else if (line[0] == 'G' || line[0] == 'g') {
                s_dry_request = true;
            } else if (line[0] == 'M' || line[0] == 'm') {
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

/* ---- Mision: puente entre el controlador y el hardware ------------------------------- */
static EXT_RAM_BSS_ATTR lap_mission_t s_mission;      /* grande: fuera de la pila */
static bool s_running;             /* START pulsado y la vuelta sin terminar */
static bool s_start_edge;          /* flanco de arranque pendiente para el controlador */
static float s_target_cm_s;        /* velocidad pedida por el controlador */
static float s_steer_deg;
static uint64_t s_last_scan_us;
static float s_yaw_deg;            /* rumbo acumulado desde el encendido (horario), para $T */

/* ---- Grabadora de la corrida ------------------------------------------------------------
 * Cada barrido en marcha se guarda en la PSRAM con la posicion, el rumbo y lo que se ordeno. Se
 * descarga por USB con "D" (docs/datos/mapear_pista.py descargar) SIN apagar ni reiniciar la placa.
 * Se acumulan todas las corridas hasta llenar; "C" la vacia. */
#define REC_MAX   4000               /* barridos: unos 6 minutos de marcha */
#define REC_PTS    128
#define REC_OBJ      6
typedef struct {
    uint32_t t_ms;
    int32_t enc;
    int16_t yaw10, steer10, v_cmd;
    uint8_t run, corners, flags, n;      /* flags: 1 pose en el campo, 2 manda IT, 4 plan listo, 8 en seco */
    int16_t angle10[REC_PTS];
    uint16_t mm[REC_PTS];
    /* Lo que decia la camara en ese momento (solo registro). */
    uint16_t cam_age_ms, cam_seq;
    uint8_t line_orange, line_blue, n_obj, obj_color[REC_OBJ];
    int16_t obj_bearing10[REC_OBJ];
    uint16_t obj_mm[REC_OBJ];
} rec_t;
static EXT_RAM_BSS_ATTR rec_t s_rec[REC_MAX];
static uint32_t s_rec_n;
static uint8_t s_rec_run;
static bool s_dry;                       /* mision en seco */

static void record_scan(const local_lidar_point_t *pts, size_t n)
{
    if (!s_running || s_rec_n >= REC_MAX) return;
    rec_t *r = &s_rec[s_rec_n];
    const wro_controller_t *c = &s_mission.rt.controller;
    int32_t enc = 0;
    hw_encoders_counts(&enc);
    r->t_ms = (uint32_t)(esp_timer_get_time() / 1000);
    r->enc = enc;
    r->yaw10 = (int16_t)lrintf(remainderf(s_yaw_deg, 360.0f) * 10.0f);
    r->steer10 = (int16_t)lrintf(s_steer_deg * 10.0f);
    r->v_cmd = (int16_t)s_target_cm_s;
    r->run = s_rec_run;
    r->corners = (uint8_t)c->corners_done;
    r->flags = (uint8_t)((c->arena.valid ? 1 : 0) | (c->it_engaged ? 2 : 0) | (c->it_plan.valid ? 4 : 0) | (s_dry ? 8 : 0));
    const size_t step = n > REC_PTS ? (n + REC_PTS - 1) / REC_PTS : 1;
    uint8_t m = 0;
    for (size_t i = 0; i < n && m < REC_PTS; i += step) {
        if (!pts[i].valid || pts[i].distance_cm < MIN_VALID_CM || pts[i].distance_cm > MAX_VALID_CM) continue;
        r->angle10[m] = (int16_t)lrintf(pts[i].angle_deg * 10.0f);
        r->mm[m] = (uint16_t)lrintf(pts[i].distance_cm * 10.0f);
        ++m;
    }
    r->n = m;
    static camera_table_t cam;
    const uint32_t age = hw_cam_log_last(&cam);
    r->cam_age_ms = age > 65535u ? 65535u : (uint16_t)age;
    r->cam_seq = age == UINT32_MAX ? 0 : cam.sequence;
    r->line_orange = age == UINT32_MAX ? 0 : cam.line_orange_row;
    r->line_blue = age == UINT32_MAX ? 0 : cam.line_blue_row;
    r->n_obj = 0;
    for (size_t i = 0; age != UINT32_MAX && i < cam.object_count && r->n_obj < REC_OBJ; ++i) {
        if (!cam.objects[i].valid) continue;
        r->obj_color[r->n_obj] = cam.objects[i].color;
        r->obj_bearing10[r->n_obj] = (int16_t)lrintf(cam.objects[i].bearing_deg * 10.0f);
        r->obj_mm[r->n_obj] = (uint16_t)lrintf(cam.objects[i].distance_cm * 10.0f);
        ++r->n_obj;
    }
    ++s_rec_n;
}

static void dump_records(void)
{
    static char line[2200];
    printf("$R_INI %u\n", (unsigned)s_rec_n);
    for (uint32_t k = 0; k < s_rec_n; ++k) {
        const rec_t *r = &s_rec[k];
        size_t ln = (size_t)snprintf(line, sizeof(line), "$R %u %u %u %ld %d %d %d %u %u [", (unsigned)k, r->run, (unsigned)r->t_ms,
                                     (long)r->enc, r->yaw10, r->steer10, r->v_cmd, r->corners, r->flags);
        for (int i = 0; i < r->n && ln + 20 < sizeof(line); ++i)
            ln += (size_t)snprintf(line + ln, sizeof(line) - ln, "%s[%d,%u]", i ? "," : "", r->angle10[i], r->mm[i]);
        snprintf(line + ln, sizeof(line) - ln, "]\n");
        fputs(line, stdout);
        /* $C: la camara en ese mismo barrido. */
        ln = (size_t)snprintf(line, sizeof(line), "$C %u %u %u %u %u [", (unsigned)k, r->cam_age_ms, r->cam_seq,
                              r->line_orange, r->line_blue);
        for (int i = 0; i < r->n_obj; ++i)
            ln += (size_t)snprintf(line + ln, sizeof(line) - ln, "%s[%u,%d,%u]", i ? "," : "", r->obj_color[i],
                                   r->obj_bearing10[i], r->obj_mm[i]);
        snprintf(line + ln, sizeof(line) - ln, "]\n");
        fputs(line, stdout);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(3));
    }
    printf("$R_FIN %u\n", (unsigned)s_rec_n);
}

static uint64_t hal_now(void *ctx) { (void)ctx; return (uint64_t)esp_timer_get_time(); }

static bool hal_start(void *ctx)
{
    (void)ctx;
    const bool edge = s_start_edge;
    s_start_edge = false;
    return edge;
}

static bool hal_gyro(void *ctx, float *dps, uint64_t *t_us)
{
    static uint64_t prev_us;
    if (!hw_imu_poll_gyro(ctx, dps, t_us)) return false;
    if (prev_us) s_yaw_deg += *dps * (float)(*t_us - prev_us) * 1e-6f;
    prev_us = *t_us;
    return true;
}

/* $L: puntos del LiDAR para el radar/mapa de la pagina. */
static void send_scan(const local_lidar_point_t *pts, size_t n)
{
    static char line[2048];
    static uint32_t scans;
    size_t ln = (size_t)snprintf(line, sizeof(line), "$L [");
    const size_t step = n > 120 ? (n / 120) : 1;
    bool first = true;
    for (size_t i = 0; i < n; i += step) {
        const float d = pts[i].distance_cm;
        if (!pts[i].valid || d < MIN_VALID_CM || d > MAX_VALID_CM) continue;
        if (ln + 24 >= sizeof(line)) break;
        ln += (size_t)snprintf(line + ln, sizeof(line) - ln, first ? "[%.1f,%.0f]" : ",[%.1f,%.0f]",
                               (double)pts[i].angle_deg, (double)d);
        first = false;
    }
    ln += (size_t)snprintf(line + ln, sizeof(line) - ln, "]\n");
    fputs(line, stdout);
    if (++scans % 5 == 0) remote_link_write(line, ln);   /* a distancia, 1 de cada 5 barridos */
}

static bool hal_scan(void *ctx, local_lidar_point_t *pts, size_t cap, size_t *count, uint64_t *t_us)
{
    if (!hw_lidar_poll_scan(ctx, pts, cap, count, t_us)) return false;
    s_last_scan_us = (uint64_t)esp_timer_get_time();
    send_scan(pts, *count);
    record_scan(pts, *count);
    remove_body_returns(pts, *count);
    return true;
}

static void hal_drive(void *ctx, float steer_deg, float speed_cm_s, float yaw_rate_dps)
{
    (void)ctx;
    (void)yaw_rate_dps;
    s_steer_deg = s_running ? steer_deg : 0.0f;
    /* El motor lo aplica el lazo de velocidad. Quieto mientras busca su posicion en el campo. */
    s_target_cm_s = s_running && !lap_mission_holding(&s_mission) ? speed_cm_s : 0.0f;
}

/* Plan de IT en el nucleo 1; el candado evita que se reinicie el controlador a mitad de una rebanada. */
static SemaphoreHandle_t s_it_lock;

static void it_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(s_it_lock, portMAX_DELAY);
        const bool busy = wro_controller_it_worker_step(&s_mission.rt.controller, 200);
        xSemaphoreGive(s_it_lock);
        vTaskDelay(busy ? 1 : pdMS_TO_TICKS(20));
    }
}

static void mission_reset(void)
{
    const p4_hal_t hal = {.now_us = hal_now, .start_pressed = hal_start, .poll_scan = hal_scan,
                          .poll_gyro = hal_gyro, .drive = hal_drive};
    static wro_controller_config_t cfg;
    lap_mission_config(&cfg, (float)CONFIG_WRO_SERVO_LEFT_DEG, (float)CONFIG_WRO_SERVO_RIGHT_DEG);
    s_running = false;
    s_start_edge = false;
    xSemaphoreTake(s_it_lock, portMAX_DELAY);
    lap_mission_init(&s_mission, &hal, &cfg);
    xSemaphoreGive(s_it_lock);
    s_target_cm_s = 0.0f;
    s_steer_deg = 0.0f;
}

static void mission_stop(const char *why)
{
    const wro_command_t last = s_mission.rt.last;
    mission_reset();
    hw_motors_stop();
    hw_steering_set(0.0f);
    ESP_LOGW(TAG, "PARADO: %s (esquinas=%d, rumbo=%.0f)", why, last.corners, (double)last.yaw_deg);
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
    hw_cam_log_init();                       /* solo registro: no llega al controlador */
    start_button_init();
    xTaskCreate(manual_rx_task, "manual_rx", 3072, NULL, 2, NULL);

    ESP_LOGI(TAG, "Prueba-1 iniciada: servo=%s (TX=%d RX=%d IZQ=%d CEN=%d DER=%d), LiDAR RX=%d, boton START=%d, motores=%s",
             steer_ok ? "OK" : "ERROR",
             CONFIG_WRO_SERVO_TX_GPIO, CONFIG_WRO_SERVO_RX_GPIO,
             CONFIG_WRO_SERVO_LEFT_POS, CONFIG_WRO_SERVO_CENTER_POS, CONFIG_WRO_SERVO_RIGHT_POS,
             CONFIG_WRO_LIDAR_RX_GPIO, CONFIG_WRO_START_GPIO,
             CONFIG_WRO_MOTORS_ENABLED ? "ON" : "OFF");
    ESP_LOGI(TAG, "Parado: pulsa START (GPIO%d) para dar %d vueltas", CONFIG_WRO_START_GPIO, LAP_MISSION_LAPS);

    hw_steering_set(0.0f);
    hw_motors_stop();

    s_it_lock = xSemaphoreCreateMutex();
    mission_reset();
    xTaskCreatePinnedToCore(it_worker_task, "it_worker", 16384, NULL, 3, NULL, 1);
    uint64_t last_log_us = 0;
    uint64_t last_steer_retry_us = (uint64_t)esp_timer_get_time();
    uint64_t start_at_us = 0;          /* arranque pendiente */
    uint64_t run_start_us = 0;
    uint64_t speed_us = last_steer_retry_us;
    int32_t speed_counts = 0;
    float speed_meas = 0.0f, duty = 0.0f;
    speed_loop_t speed = {0};
    uint32_t step_max_us = 0;
    bool was_manual = false;
    uint64_t last_t_us = 0;
    uint64_t prev_counts_us = last_steer_retry_us;
    int32_t prev_counts = 0;
    float prev_dist_mm = 0.0f;

    for (;;) {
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

        /* Quieto = motor sin orden y encoder sin cambiar: ahi se re-mide el sesgo del giroscopio. */
        static int32_t still_counts = 0;
        int32_t counts_now = 0;
        const bool enc_now = hw_encoders_counts(&counts_now);
        hw_imu_set_still(enc_now && counts_now == still_counts && !manual && fabsf(s_target_cm_s) < 0.5f);
        still_counts = counts_now;

        hw_tof_poll();

        /* Mientras llega un firmware nuevo, todo parado. */
        if (remote_link_ota_busy()) {
            if (s_running || start_at_us) { start_at_us = 0; mission_stop("actualizacion remota"); }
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
            const float cmd_pct = manual ? s_manual_pct : copysignf(100.0f * duty, s_target_cm_s);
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
                   tof_ok ? 1 : 0, (unsigned)tof_mm, (double)s_yaw_deg, (double)hw_imu_bias_dps(),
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
            if (s_running || start_at_us) {
                start_at_us = 0;
                mission_stop("boton START");
            } else if (!hw_steering_ready()) {
                ESP_LOGE(TAG, "START ignorado: el servo no responde (bateria?)");
            } else if (!s_last_scan_us || now_us - s_last_scan_us > LIDAR_WATCHDOG_US) {
                ESP_LOGE(TAG, "START ignorado: sin datos del LiDAR");
            } else {
                mission_reset();
                start_at_us = now_us + START_DELAY_US;
                ESP_LOGI(TAG, "START: arranca en 1 s");
            }
        }
        if (s_dry_request) {                       /* banco: la mision corre, nada se mueve */
            s_dry_request = false;
            if (s_running || start_at_us) { start_at_us = 0; s_dry = false; mission_stop("fin del arranque en seco"); }
            else { mission_reset(); s_dry = true; start_at_us = now_us + START_DELAY_US; ESP_LOGI(TAG, "EN SECO: arranca en 1 s"); }
        }
        if (!s_running && s_dump_request) { s_dump_request = false; dump_records(); }
        if (!s_running && s_clear_request) { s_clear_request = false; s_rec_n = 0; ESP_LOGI(TAG, "grabadora vacia"); }
        if (start_at_us && now_us >= start_at_us) {
            start_at_us = 0;
            ++s_rec_run;
            s_running = true;
            s_start_edge = true;
            run_start_us = now_us;
            speed = (speed_loop_t){0};
        }

        /* Encoder -> odometria del controlador; luego el controlador (IMU, LiDAR, decisiones). */
        hw_encoders_feed(&s_mission.rt.controller, (uint64_t)esp_timer_get_time());
        const uint64_t step_t0 = (uint64_t)esp_timer_get_time();
        const uint64_t scan_before = s_last_scan_us;
        lap_mission_step(&s_mission);
        /* La vigilancia del LiDAR cuenta desde que el barrido termino de procesarse: el calculo no es silencio. */
        if (s_last_scan_us != scan_before) s_last_scan_us = (uint64_t)esp_timer_get_time();
        const uint32_t step_us = (uint32_t)((uint64_t)esp_timer_get_time() - step_t0);
        if (step_us > step_max_us) step_max_us = step_us;
        if (s_running && step_us > 100000u) ESP_LOGW(TAG, "ciclo lento del controlador: %u ms", (unsigned)(step_us / 1000));

        if (s_running) {
            if (lap_mission_done(&s_mission)) {
                ESP_LOGI(TAG, "VUELTAS TERMINADAS en %.1f s", (double)(now_us - run_start_us) * 1e-6);
                mission_stop("vueltas completas");
            } else if (s_mission.rt.controller.phase == WRO_PHASE_FAULT) {
                mission_stop("fallo del controlador");
            } else if (!s_dry && !hw_steering_ready()) {
                mission_stop("el servo dejo de responder");
            } else if (now_us - s_last_scan_us > LIDAR_WATCHDOG_US && (uint64_t)esp_timer_get_time() - s_last_scan_us > LIDAR_WATCHDOG_US) {
                mission_stop("sin datos del LiDAR");
            } else if (speed.stalled) {
                mission_stop("motor trabado");
            } else if (now_us - run_start_us > LAP_TIMEOUT_US) {
                mission_stop("150 s sin terminar");
            }
        }

        /* Volante y velocidad en lazo cerrado. */
        if (now_us - speed_us >= SPEED_PERIOD_US) {
            const float dt = (float)(now_us - speed_us) * 1e-6f;
            int32_t c = 0;
            hw_encoders_counts(&c);
            const float cm = (float)labs((long)(c - speed_counts)) / (float)hw_encoders_counts_per_rev() *
                             (float)CONFIG_WRO_MOTOR_GEAR_TEETH / (float)CONFIG_WRO_DIFF_GEAR_TEETH *
                             (float)M_PI * 0.1f * (float)CONFIG_WRO_WHEEL_DIAMETER_MM;
            speed_meas += 0.5f * (cm / dt - speed_meas);
            speed_counts = c;
            speed_us = now_us;
            if (!manual && s_dry) {
                duty = 0.0f;
                hw_motors_stop();
            } else if (!manual) {
                duty = speed_loop_update(&speed, s_running ? s_target_cm_s : 0.0f, speed_meas, dt);
                if (duty > 0.0f) {
                    const int d = speed.dir;
                    hw_encoders_set_direction(d, d);
                    hw_motors_drive((float)d * duty * (float)CONFIG_WRO_MOTOR_MAX_CM_S, 0.0f);
                } else {
                    hw_motors_stop();
                }
            }
        }
        static float sent_deg = 1000.0f;       /* solo se escribe al servo cuando cambia */
        if (!s_running && !start_at_us) s_dry = false;
        if (!s_running || manual || s_dry) sent_deg = 1000.0f;
        else if (fabsf(s_steer_deg - sent_deg) >= 0.5f) { sent_deg = s_steer_deg; hw_steering_set(sent_deg); }

        if (now_us - last_log_us >= 500000ULL) {
            last_log_us = now_us;
            {
                static camera_table_t cam;
                static uint32_t prev_tables, ticks;
                uint32_t tables, bytes, errors;
                const uint32_t age = hw_cam_log_last(&cam);
                hw_cam_log_stats(&tables, &bytes, &errors);
                if (++ticks % 2 == 0) {                  /* una linea por segundo */
                    char o[160] = "";
                    size_t ol = 0;
                    for (size_t i = 0; age != UINT32_MAX && i < cam.object_count && ol + 40 < sizeof(o); ++i)
                        if (cam.objects[i].valid)
                            ol += (size_t)snprintf(o + ol, sizeof(o) - ol, " [color %u a %.0f deg, %.0f cm]", cam.objects[i].color,
                                                   (double)cam.objects[i].bearing_deg, (double)cam.objects[i].distance_cm);
                    ESP_LOGI(TAG, "camara: %u tablas/s, total %u, errores I2C %u, linea naranja=%u azul=%u, objetos:%s",
                             (unsigned)(tables - prev_tables), (unsigned)tables, (unsigned)errors,
                             age == UINT32_MAX ? 0 : cam.line_orange_row, age == UINT32_MAX ? 0 : cam.line_blue_row, ol ? o : " ninguno");
                    prev_tables = tables;
                }
            }
            if (s_running) ESP_LOGI(TAG, "ciclo max=%u ms%s", (unsigned)(step_max_us / 1000), s_dry ? " (EN SECO)" : "");
            step_max_us = 0;
            const wro_command_t *m = &s_mission.rt.last;
            ESP_LOGI(TAG, "run=%d fase=%d esquinas=%d | frente=%.0f izq=%.0f der=%.0f cm | volante=%.0f v=%.0f/%.0f cm/s pwm=%.0f%% rumbo=%.0f",
                     s_running, (int)m->phase, m->corners, (double)m->front_cm, (double)m->left_cm, (double)m->right_cm,
                     (double)s_steer_deg, (double)speed_meas, (double)s_target_cm_s, (double)(100.0f * duty), (double)m->yaw_deg);
            const wro_controller_t *c = &s_mission.rt.controller;
            if (s_running)
                ESP_LOGI(TAG, "IT: pose=%d plan=%d manda=%d cedio=%d motivo_fallo=%d", c->arena.valid, c->it_plan.valid,
                         c->it_engaged, c->it_drops, c->it_fail_why);
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
