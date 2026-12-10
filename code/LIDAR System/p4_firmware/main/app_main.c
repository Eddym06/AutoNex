/* Firmware de competicion del P4 (WRO Future Engineers 2026).
 *
 * START (GPIO48): a 1 s arranca la corrida. Por defecto en MODO AUTONOMO (CONFIG_WRO_MISSION_MODE = 0): el robot decide solo
 * que corrida es (ver orchestrator/lap_mission.h):
 *   - dentro del cajon al pulsar START  -> sale, da 3 vueltas y vuelve a aparcar;
 *   - en el carril                      -> 3 vueltas (la primera hace el mapa, despues manda la trayectoria inteligente IT);
 *                                          si vio el cajon lo busca y aparca, si no para en la seccion de salida.
 * Los modos manuales (1..4) se eligen sin recompilar con "O <n>" por la consola USB (queda guardado en NVS).
 * Pulsar START en marcha detiene el carro.
 * La logica esta en orchestrator/lap_mission.c + wro_controller.c (la misma del simulador); aqui solo se conectan los sensores
 * y actuadores de este chasis:
 *   - LiDAR: se descartan los rebotes del propio carro.
 *   - Camara del S3 (UART2, RX GPIO4): tablas de objetos de color para el controlador.
 *   - ToF frontal (I2C propio, GPIO5/6): obstaculos por debajo del plano del LiDAR.
 *   - Motor: velocidad en lazo cerrado con el encoder (shared/speed_loop.h).
 *   - Paradas: sin LiDAR, sin servo, motor trabado o 178 s sin terminar (el reglamento da 180). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "axle_encoder.h"
#include "hw_camera.h"
#include "hw_espnow.h"
#include "hw_encoders.h"
#include "hw_imu.h"
#include "hw_lidar.h"
#include "hw_motors.h"
#include "hw_steering.h"
#include "hw_tof.h"
#include "lap_mission.h"
#include "remote_link.h"
#include "perf_bench.h"
#include "speed_loop.h"
#include "wro_config.h"
#include "steering_cal.h"

static const char *TAG = "prueba1";

#define MIN_VALID_CM        6.0f    /* ignora rebotes propios del chasis (solo $L) */
#define MAX_VALID_CM      600.0f

/* Distancia del centro del LiDAR a cada borde del carro (cm), medida el 7 dic en los cuatro
 * lados con objetos a 12,7 cm del borde del chasis (25,8 x 11,8 cm). */
#define LIDAR_TO_FRONT_CM  22.8f
#define LIDAR_TO_RIGHT_CM   5.2f
#define LIDAR_TO_LEFT_CM    6.6f
#define LIDAR_TO_REAR_CM    5.5f    /* 3,0 + 2,5 cm de la bateria, que ahora va detras */
#define BODY_MARGIN_CM      1.0f    /* pegado al borde = piezas del propio carro */

#define START_DELAY_US      1000000ULL   /* de START a la marcha: para quitar la mano */
#define LIDAR_WATCHDOG_US    450000ULL
#define SPEED_PERIOD_US       40000ULL   /* lazo de velocidad a 25 Hz */
#define LAP_TIMEOUT_US    178000000ULL   /* el reglamento da 3 minutos */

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

/* Nivel crudo del boton para el panel: 1 = pulsado, 0 = suelto, -1 = sin boton (GPIO < 0). */
static int start_button_level(void)
{
    if (CONFIG_WRO_START_GPIO < 0) return -1;
    return gpio_get_level((gpio_num_t)CONFIG_WRO_START_GPIO) == 0 ? 1 : 0;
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
/* Banco general (9-dic-2026): "A <grados>" mueve el volante (derecha +), "R <cm/s> <cm>" corre una rampa de aceleracion y frenado
 * con los mismos topes de la IT (LAP_IT_ACCEL/BRAKE) y manda registros $R a 25 Hz. Nada de esto arranca solo. */
static volatile float s_bench_deg;
static volatile bool s_bench_deg_new;
static volatile float s_ramp_v, s_ramp_dist;
static volatile bool s_ramp_req, s_ramp_abort, s_ramp_air;   /* s_ramp_air: carro levantado, sin la guarda del ToF */
static volatile bool s_pos_req;
/* Corrida (mission_mode_t): por defecto CONFIG_WRO_MISSION_MODE (0 = autonomo); "O <n>" la cambia y la guarda en NVS. */
static volatile int s_mode = CONFIG_WRO_MISSION_MODE;
static volatile int s_mode_req = -1;

/* Ajustes del controlador en caliente (pestana Mision del panel): "K <clave> <valor>" los acumula, "KS" los guarda en NVS,
 * "KC" los borra y "KD" los lista. Se aplican sobre la configuracion de la corrida al reiniciarla (nunca en marcha). */
#define OVER_MAX 3072
static char s_over[OVER_MAX];
static SemaphoreHandle_t s_over_lock;
static volatile bool s_cfg_req, s_imu_reset_req, s_lidar_reset_req;
/* Prueba del boton START desde el panel: "B 1" (se repite cada pocos segundos) hace que las pulsaciones solo se cuenten y no
 * arranquen ni detengan la corrida; sin "B 1" durante 5 s vuelve solo a lo normal (si el panel se cierra, el boton vuelve a funcionar). */
static volatile int64_t s_btn_test_until_us;
static volatile uint32_t s_btn_presses;

static void over_set(const char *key, const char *val)
{
    static wro_controller_config_t scratch;
    wro_controller_config_default(&scratch);
    if (!wro_controller_config_set(&scratch, key, val)) { printf("$K_ERR %s %s\n", key, val); return; }
    xSemaphoreTake(s_over_lock, portMAX_DELAY);
    char *p = s_over;
    const size_t kl = strlen(key);
    while (*p) {                                   /* quita la linea anterior de la misma clave */
        char *eol = strchr(p, '\n');
        if (!eol) { *p = 0; break; }
        if (!strncmp(p, key, kl) && p[kl] == ' ') { memmove(p, eol + 1, strlen(eol + 1) + 1); continue; }
        p = eol + 1;
    }
    const size_t used = strlen(s_over);
    if (used + kl + strlen(val) + 3 < OVER_MAX) snprintf(s_over + used, OVER_MAX - used, "%s %s\n", key, val);
    else printf("$K_ERR lleno\n");
    xSemaphoreGive(s_over_lock);
    s_cfg_req = true;
    printf("$K_OK %s %s\n", key, val);
}

static void over_apply(wro_controller_config_t *cfg)
{
    static char tmp[OVER_MAX];
    xSemaphoreTake(s_over_lock, portMAX_DELAY);
    memcpy(tmp, s_over, sizeof tmp);
    xSemaphoreGive(s_over_lock);
    for (char *line = strtok(tmp, "\n"); line; line = strtok(NULL, "\n")) {
        char *sp = strchr(line, ' ');
        if (!sp) continue;
        *sp = 0;
        wro_controller_config_set(cfg, line, sp + 1);
    }
}

static void over_save(bool clear)
{
    nvs_handle_t h;
    if (nvs_open("wro", NVS_READWRITE, &h) != ESP_OK) { printf("$K_ERR nvs\n"); return; }
    xSemaphoreTake(s_over_lock, portMAX_DELAY);
    if (clear) { s_over[0] = 0; nvs_erase_key(h, "over"); }
    else nvs_set_blob(h, "over", s_over, strlen(s_over) + 1);
    xSemaphoreGive(s_over_lock);
    nvs_commit(h);
    nvs_close(h);
    if (clear) s_cfg_req = true;
    printf(clear ? "$K_CLEARED\n" : "$K_SAVED\n");
}

static void cfg_dump(void);

static void over_dump(void)
{
    static char tmp[OVER_MAX];
    xSemaphoreTake(s_over_lock, portMAX_DELAY);
    memcpy(tmp, s_over, sizeof tmp);
    xSemaphoreGive(s_over_lock);
    for (char *line = strtok(tmp, "\n"); line; line = strtok(NULL, "\n")) printf("$K %s\n", line);
    printf("$K_END\n");
}

static void mode_load(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("wro", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "mode", &v) == ESP_OK && v <= 4) s_mode = v;
        size_t len = sizeof s_over;
        if (nvs_get_blob(h, "over", s_over, &len) != ESP_OK) s_over[0] = 0;
        s_over[OVER_MAX - 1] = 0;
        int16_t off = 0;
        if (nvs_get_i16(h, "tofoff", &off) == ESP_OK) hw_tof_set_offset_mm(off);
        nvs_close(h);
    }
}

static void mode_save(int mode)
{
    nvs_handle_t h;
    if (nvs_open("wro", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "mode", (uint8_t)mode);
        nvs_commit(h);
        nvs_close(h);
    }
}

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

    char line[96];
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
            } else if (line[0] == 'A' || line[0] == 'a') {
                float d = strtof(line + 1, NULL);
                if (d > (float)CONFIG_WRO_SERVO_RIGHT_DEG) d = (float)CONFIG_WRO_SERVO_RIGHT_DEG;
                if (d < -(float)CONFIG_WRO_SERVO_LEFT_DEG) d = -(float)CONFIG_WRO_SERVO_LEFT_DEG;
                s_bench_deg = d;
                s_bench_deg_new = true;
            } else if (line[0] == 'R' || line[0] == 'r') {
                float v = 0.0f, dist = 0.0f;
                char air = 0;
                const int nr = sscanf(line + 1, "%f %f %c", &v, &dist, &air);
                if (nr >= 2 && v > 5.0f && v <= 130.0f && dist >= 20.0f && dist <= 400.0f) {
                    s_ramp_v = v; s_ramp_dist = dist; s_ramp_air = (nr == 3 && (air == 'a' || air == 'A')); s_ramp_req = true;
                } else ESP_LOGW(TAG, "R <5..130 cm/s> <20..400 cm> [a]: orden ignorada");
            } else if (line[0] == 'O' || line[0] == 'o') {
                const long m = strtol(line + 1, NULL, 10);
                if (m >= 0 && m <= 4) s_mode_req = (int)m;
                else ESP_LOGW(TAG, "O <0..4>: 0 AUTONOMO, 1 libre, 2 obstaculos, 3 obstaculos y aparcar, 4 cajon a cajon");
            } else if (line[0] == 'K' || line[0] == 'k') {
                char key[48], val[40];
                if (line[1] == 'S' || line[1] == 's') over_save(false);
                else if (line[1] == 'C' || line[1] == 'c') over_save(true);
                else if (line[1] == 'D' || line[1] == 'd') over_dump();
                else if (line[1] == 'G' || line[1] == 'g') cfg_dump();
                else if (sscanf(line + 1, "%47s %39s", key, val) == 2) over_set(key, val);
                else printf("$K_ERR formato\n");
            } else if (line[0] == 'B' || line[0] == 'b') {
                s_btn_test_until_us = strtol(line + 1, NULL, 10) ? esp_timer_get_time() + 5000000LL : 0;
            } else if (line[0] == 'I' || line[0] == 'i') {
                s_imu_reset_req = true;
            } else if (line[0] == 'Z' || line[0] == 'z') {
                s_lidar_reset_req = true;
            } else if (line[0] == 'F' || line[0] == 'f') {   /* ToF: correccion en mm (calibracion con distancia conocida) */
                const int off = (int)strtol(line + 1, NULL, 10);
                if (off >= -500 && off <= 500) {
                    hw_tof_set_offset_mm(off);
                    nvs_handle_t h;
                    if (nvs_open("wro", NVS_READWRITE, &h) == ESP_OK) { nvs_set_i16(h, "tofoff", (int16_t)off); nvs_commit(h); nvs_close(h); }
                    printf("$F %d\n", off);
                } else printf("$K_ERR tof\n");
            } else if (line[0] == 'P' || line[0] == 'p') {
                s_pos_req = true;
            } else if (line[0] == 'X' || line[0] == 'x') {
                s_ramp_abort = true;
                s_manual_pct = 0.0f;
                s_manual_us = esp_timer_get_time();
            } else if (line[0] == 'S' || line[0] == 's') {
                s_ramp_abort = true;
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

/* "KG": configuracion activa del controlador (por defecto de la corrida + ajustes), una linea "$C clave valor" por campo. */
static void cfg_dump(void)
{
    const size_t cap = 24000;
    char *buf = malloc(cap);
    if (!buf) { printf("$K_ERR memoria\n"); return; }
    wro_controller_config_format(&s_mission.rt.controller.cfg, buf, cap);
    for (char *line = strtok(buf, "\n"); line; line = strtok(NULL, "\n")) printf("$C %s\n", line);
    printf("$C_END\n");
    free(buf);
}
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
typedef struct {
    uint32_t t_ms;
    int32_t enc;
    int16_t yaw10, steer10, v_cmd;
    uint8_t run, corners, flags, n;      /* flags: 1 pose en el campo, 2 manda IT, 4 plan listo, 8 en seco */
    int16_t angle10[REC_PTS];
    uint16_t mm[REC_PTS];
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
                          .poll_gyro = hal_gyro, .read_camera = hw_camera_read, .drive = hal_drive};
    static wro_controller_config_t cfg;
    lap_mission_config_mode(&cfg, (float)CONFIG_WRO_SERVO_LEFT_DEG, (float)CONFIG_WRO_SERVO_RIGHT_DEG, (mission_mode_t)s_mode);
    cfg.tof_enabled = CONFIG_WRO_TOF_ENABLED;   /* el interruptor del Panel manda; "K tof_enabled" lo puede cambiar en caliente */
    over_apply(&cfg);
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
#if CONFIG_WRO_PERF_BENCH
    /* Banco de rendimiento: mide el MISMO C con datos sinteticos y NO vuelve (ver perf_bench.c).
     * Se compila solo con CONFIG_WRO_PERF_BENCH=y, asi que el firmware normal no cambia. */
    perf_bench_run();
#endif
    hw_motors_safe_boot();
    s_over_lock = xSemaphoreCreateMutex();
    init_nvs();
    remote_link_start();
    mode_load();

    hw_motors_init();
    const bool steer_ok = hw_steering_init();
    hw_lidar_init();
    hw_encoders_init();
    hw_imu_init();
#if CONFIG_WRO_TOF_ENABLED
    hw_tof_init();
#endif
    hw_camera_init();   /* enlace con el S3: sin esto el P4 no lee la camara */
    hw_espnow_init();   /* la camara manda la tabla por ESP-NOW (canal 6) */
    start_button_init();
    xTaskCreate(manual_rx_task, "manual_rx", 3072, NULL, 2, NULL);

    ESP_LOGI(TAG, "Prueba-1 iniciada: servo=%s (TX=%d RX=%d IZQ=%d CEN=%d DER=%d), LiDAR RX=%d, boton START=%d, motores=%s",
             steer_ok ? "OK" : "ERROR",
             CONFIG_WRO_SERVO_TX_GPIO, CONFIG_WRO_SERVO_RX_GPIO,
             CONFIG_WRO_SERVO_LEFT_POS, CONFIG_WRO_SERVO_CENTER_POS, CONFIG_WRO_SERVO_RIGHT_POS,
             CONFIG_WRO_LIDAR_RX_GPIO, CONFIG_WRO_START_GPIO,
             CONFIG_WRO_MOTORS_ENABLED ? "ON" : "OFF");
    ESP_LOGI(TAG, "Parado: pulsa START (GPIO%d) para dar %d vueltas. Corrida: %s (O <0..4> la cambia)", CONFIG_WRO_START_GPIO, LAP_MISSION_LAPS,
             mission_mode_name((mission_mode_t)s_mode));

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
    bool ramp_on = false;
    uint64_t pos_read_at = 0;
    float ramp_tgt = 0.0f, ramp_travel = 0.0f, ramp_peak = 0.0f;
    uint64_t ramp_t0 = 0;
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
        hw_imu_set_still(enc_now && counts_now == still_counts && !manual && !ramp_on && fabsf(s_target_cm_s) < 0.5f);
        still_counts = counts_now;

#if CONFIG_WRO_TOF_ENABLED
        hw_tof_poll();
#endif
        {   /* ToF -> controlador (obstaculos por debajo del LiDAR). */
            uint16_t tof_mm = 0;
            bool tof_valid = false;
            uint64_t tof_t = 0;
            if (hw_tof_take(&tof_mm, &tof_valid, &tof_t))
                wro_controller_tof(&s_mission.rt.controller, tof_t, (float)tof_mm * 0.1f, tof_valid);
        }
        if (s_mode_req >= 0 && !s_running && !start_at_us) {
            s_mode = s_mode_req;
            s_mode_req = -1;
            mode_save(s_mode);
            mission_reset();
            ESP_LOGW(TAG, "corrida: %s (guardada)", mission_mode_name((mission_mode_t)s_mode));
        }

        if (!s_running && !start_at_us) {
            if (s_cfg_req) { s_cfg_req = false; mission_reset(); }
            if (s_imu_reset_req) {
                s_imu_reset_req = false;
                hw_motors_stop();
                hw_imu_reset();
                s_yaw_deg = 0.0f;
                printf("$I bias=%.3f\n", (double)hw_imu_bias_dps());
            }
            if (s_lidar_reset_req) { s_lidar_reset_req = false; hw_lidar_reset(); printf("$Z ok\n"); }
        }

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
            uint32_t cam_bytes = 0, cam_lost = 0;
            bool cam_ok = false;
            hw_camera_stats(&cam_bytes, &cam_lost, &cam_ok);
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
            static char tline[640];
            const int tn = snprintf(tline, sizeof(tline), "$T {\"t\":%lld,\"enc_ok\":%d,\"enc\":%ld,\"cps\":%.1f,\"deg\":%.1f,\"dist_mm\":%.1f,"
                   "\"speed_cm_s\":%.1f,\"cmd\":%.0f,"
                   "\"imu_n\":%lu,\"imu_err\":%lu,\"dps\":%.2f,\"acc_ok\":%d,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
                   "\"tof_en\":%d,\"tof_ok\":%d,\"tof_mm\":%u,\"tof_off\":%d,\"yaw\":%.1f,\"bias\":%.3f,"
                   "\"lid_raw\":0,\"lid_pk\":%lu,\"lid_chk\":%lu,\"lid_rev\":%lu,\"lid_pts\":%lu,"
                   "\"cam_ok\":%d,\"cam_bytes\":%lu,\"cam_lost\":%lu,\"btn\":%d,\"btn_n\":%lu,\"btn_test\":%d}\n",
                   (long long)(now_us / 1000), enc_ok ? 1 : 0, (long)counts, (double)cps,
                   (double)deg, (double)dist_mm, (double)speed_cm_s, (double)cmd_pct,
                   (unsigned long)imu_n, (unsigned long)imu_err, (double)imu_dps, acc_ok ? 1 : 0,
                   (double)acc[0], (double)acc[1], (double)acc[2],
                   CONFIG_WRO_TOF_ENABLED ? 1 : 0, tof_ok ? 1 : 0, (unsigned)tof_mm, hw_tof_offset_mm(), (double)s_yaw_deg, (double)hw_imu_bias_dps(),
                   (unsigned long)pk, (unsigned long)chk, (unsigned long)rev, (unsigned long)lid_pts,
                   cam_ok ? 1 : 0, (unsigned long)cam_bytes, (unsigned long)cam_lost,
                   start_button_level(), (unsigned long)s_btn_presses, (int64_t)now_us < s_btn_test_until_us ? 1 : 0);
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
            ++s_btn_presses;
            if ((int64_t)now_us < s_btn_test_until_us) {
                ESP_LOGI(TAG, "START (prueba): pulsacion %lu detectada, no arranca ni detiene la corrida", (unsigned long)s_btn_presses);
            } else if (s_running || start_at_us) {
                start_at_us = 0;
                mission_stop("boton START");
            } else if (!hw_steering_ready()) {
                ESP_LOGE(TAG, "START ignorado: el servo no responde (bateria?)");
            } else if (!s_last_scan_us || now_us - s_last_scan_us > LIDAR_WATCHDOG_US) {
                ESP_LOGE(TAG, "START ignorado: sin datos del LiDAR");
            } else {
                mission_reset();
                start_at_us = now_us + START_DELAY_US;
                ESP_LOGI(TAG, "START: arranca en 1 s (%s)", mission_mode_name((mission_mode_t)s_mode));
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
                ESP_LOGI(TAG, "CORRIDA TERMINADA en %.1f s (%s)", (double)(now_us - run_start_us) * 1e-6,
                         wro_run_name(s_mission.rt.controller.auto_run));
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
            /* ---- banco: rampa de aceleracion y frenado (aun sin vueltas ni IT; mismos topes que la IT) ---- */
            if (s_ramp_req && !ramp_on && !s_running && !manual) {
                s_ramp_req = false; s_ramp_abort = false;
                uint16_t tof0 = 0;
                const bool tok = hw_tof_distance_mm(&tof0);
                const float need_cm = s_ramp_dist + (s_ramp_v <= 60.0f ? 12.0f : 25.0f);   /* a baja velocidad frena en <12 cm */
                if (!s_ramp_air && (!tok || (float)tof0 / 10.0f < need_cm)) {
                    ESP_LOGE(TAG, "RAMPA NO ARRANCA: libre adelante %s%.0f cm, se piden %.0f", tok ? "" : "(sin ToF) ", tok ? (double)tof0 / 10.0 : 0.0, (double)need_cm);
                } else {
                    ramp_on = true; ramp_tgt = 0.0f; ramp_travel = 0.0f; ramp_peak = 0.0f; ramp_t0 = now_us;
                    speed = (speed_loop_t){0};
                    ESP_LOGI(TAG, "RAMPA: v=%.0f cm/s dist=%.0f cm acel=%.0f freno=%.0f cm/s2", (double)s_ramp_v, (double)s_ramp_dist,
                             (double)LAP_IT_ACCEL_CM_S2, (double)LAP_IT_BRAKE_CM_S2);
                }
            }
            if (ramp_on) {
                ramp_travel += cm;
                uint16_t tofm = 0;
                const bool tof_ok2 = hw_tof_distance_mm(&tofm);
                const wro_command_t *lc = &s_mission.rt.last;
                const bool braking = ramp_travel + ramp_tgt * ramp_tgt / (2.0f * LAP_IT_BRAKE_CM_S2) >= s_ramp_dist;
                const char *why = NULL;
                if (s_ramp_abort) why = "orden S/X";
                else if (speed.stalled) why = "motor trabado";
                else if (!s_ramp_air && tof_ok2 && tofm < 200 && !braking) why = "obstaculo a menos de 20 cm (ToF)";
                else if (!s_ramp_air && lc->front_cm < 30.0f && !braking) why = "obstaculo a menos de 30 cm (LiDAR)";
                else if ((now_us - ramp_t0) > 12000000ULL) why = "mas de 12 s";
                if (why) {
                    ESP_LOGW(TAG, "RAMPA ABORTADA: %s", why);
                    ramp_on = false; ramp_tgt = 0.0f; hw_motors_stop();
                } else {
                    /* La orden salta de golpe (como el plan de la IT) y la rampa real de la IT la suaviza. */
                    ramp_tgt = wro_controller_it_ramp_bench(&s_mission.rt.controller, ramp_tgt, braking ? 0.0f : s_ramp_v, now_us, dt);
                    if (ramp_tgt < 0.0f) ramp_tgt = 0.0f;
                    if (ramp_tgt > ramp_peak) ramp_peak = ramp_tgt;
                    if (braking && ramp_tgt <= 0.0f && speed_meas < 2.0f) {
                        ESP_LOGI(TAG, "RAMPA TERMINADA: recorrido=%.1f cm pico=%.1f cm/s en %.2f s", (double)ramp_travel, (double)ramp_peak,
                                 (double)(now_us - ramp_t0) * 1e-6);
                        ramp_on = false;
                    }
                }
                printf("$R {\"t\":%llu,\"tgt\":%.1f,\"v\":%.1f,\"enc\":%ld,\"cm\":%.2f,\"duty\":%.3f,\"yaw\":%.2f,\"tof\":%u,\"on\":%d}\n",
                       (unsigned long long)((now_us - ramp_t0) / 1000), (double)ramp_tgt, (double)speed_meas, (long)c, (double)ramp_travel,
                       (double)duty, (double)s_yaw_deg, (unsigned)tofm, ramp_on ? 1 : 0);
            }
            if (!manual && s_dry) {
                duty = 0.0f;
                hw_motors_stop();
            } else if (!manual) {
                /* En el parqueo el minimo baja a 18 cm/s: a 28 el carro se pasa de cada arco y toca los topes (simulado). */
                const wro_phase_t ph = s_mission.rt.controller.phase;
                speed.min_target = (s_running && (ph == WRO_PHASE_PARK_EXIT || ph == WRO_PHASE_PARKING || ph == WRO_PHASE_PARK_SEARCH))
                    ? SPEED_MIN_TARGET_PARK : 0.0f;
                duty = speed_loop_update(&speed, s_running ? s_target_cm_s : (ramp_on ? ramp_tgt : 0.0f), speed_meas, dt);
                if (duty > 0.0f) {
                    const int d = speed.dir;
                    hw_encoders_set_direction(d, d);
                    hw_motors_drive((float)d * duty * (float)CONFIG_WRO_MOTOR_MAX_CM_S, 0.0f);
                } else {
                    hw_motors_stop();
                }
            }
        }
        if (s_bench_deg_new && !s_running) {
            s_bench_deg_new = false;
            hw_steering_set(s_bench_deg);
            pos_read_at = now_us + 600000ULL;      /* se lee la posicion real 600 ms despues, cuando ya llego */
            printf("$A {\"t\":%llu,\"deg\":%.1f,\"ready\":%d}\n", (unsigned long long)(now_us / 1000), (double)s_bench_deg, hw_steering_ready() ? 1 : 0);
        }
        if (s_pos_req) { s_pos_req = false; pos_read_at = now_us; }
        if (pos_read_at && now_us >= pos_read_at) {
            pos_read_at = 0;
            uint16_t pos = 0; float pdeg = 0.0f;
            const bool pok = hw_steering_read(&pos, &pdeg);
            printf("$P {\"t\":%llu,\"goal\":%.1f,\"ok\":%d,\"pos\":%u,\"deg\":%.1f}\n", (unsigned long long)(now_us / 1000), (double)s_bench_deg, pok ? 1 : 0, (unsigned)pos, (double)pdeg);
        }
        static float sent_deg = 1000.0f;       /* solo se escribe al servo cuando cambia */
        if (!s_running && !start_at_us) s_dry = false;
        if (!s_running || manual || s_dry) sent_deg = 1000.0f;
        else if (fabsf(s_steer_deg - sent_deg) >= 0.5f) { sent_deg = s_steer_deg; hw_steering_set(sent_deg); }

        if (now_us - last_log_us >= 500000ULL) {
            last_log_us = now_us;
            if (s_running) ESP_LOGI(TAG, "ciclo max=%u ms%s", (unsigned)(step_max_us / 1000), s_dry ? " (EN SECO)" : "");
            step_max_us = 0;
            const wro_command_t *m = &s_mission.rt.last;
            ESP_LOGI(TAG, "run=%d fase=%d esquinas=%d | frente=%.0f izq=%.0f der=%.0f cm | volante=%.0f v=%.0f/%.0f cm/s pwm=%.0f%% rumbo=%.0f",
                     s_running, (int)m->phase, m->corners, (double)m->front_cm, (double)m->left_cm, (double)m->right_cm,
                     (double)s_steer_deg, (double)speed_meas, (double)s_target_cm_s, (double)(100.0f * duty), (double)m->yaw_deg);
            const wro_controller_t *c = &s_mission.rt.controller;
            if (s_running)
                ESP_LOGI(TAG, "IT: pose=%d plan=%d manda=%d cedio=%d motivo_fallo=%d | corrida: %s (cajon visto=%d, letreros=%d) | ToF: %.0f cm puntos=%d fantasma=%d camara=%u tablas",
                         c->arena.valid, c->it_plan.valid, c->it_engaged, c->it_drops, c->it_fail_why,
                         c->cfg.auto_mode ? wro_run_name(c->auto_run) : mission_mode_name((mission_mode_t)s_mode), c->auto_lot_seen, c->auto_signs_seen,
                         (double)c->tof_cm, c->tof_injected, c->tof_ghost, (unsigned)s_mission.rt.tables_ok);
            else if (c->cfg.auto_mode)
                ESP_LOGI(TAG, "reposo: %s (votos=%d; pared %.0f, tope delante %.0f, detras %.0f cm)", c->auto_lot_votes > 0 ? "DENTRO DEL CAJON" : "en el carril",
                         c->auto_lot_votes, (double)c->auto_lot_dbg[0], (double)c->auto_lot_dbg[1], (double)c->auto_lot_dbg[2]);
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
