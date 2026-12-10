#include "hw_lidar.h"

#include <math.h>

#include <string.h>

#include "driver/uart.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "esp_attr.h"

static const char *TAG = "lidar";

#define LIDAR_BAUD        230400
#define LIDAR_HDR0        0xAAu
#define LIDAR_HDR1        0x55u
#define LIDAR_PREAMBLE    10u              /* AA 55 CT LSN FSA(2) LSA(2) CS(2) */
#define LIDAR_MAX_LSN     255u
#define LIDAR_PKT_MAX     (LIDAR_PREAMBLE + 3u * LIDAR_MAX_LSN)
#define LIDAR_MAX_RANGE_MM 12000u
/* 230400 baudios son ~23 KB/s: con 4 KB el anillo del driver se llena en 0,18 s y cualquier
 * pausa del bucle (I2C del ToF, WiFi, una impresion) tira bytes; el paquete llega cortado y se
 * cuenta como error de checksum (visto: ~1,6 por vuelta con 4 KB). Con 16 KB aguanta 0,7 s. */
#define LIDAR_RX_BUF      16384
#define LD19_HDR          0x54u
#define LD19_VER_LEN      0x2Cu
#define LD19_PKT_LEN      47u
#define LD19_PTS          12u

/* Los dos barridos (en curso y listo) son lo mas grande de este modulo: van a PSRAM para no
 * gastar DRAM, que con ESP-NOW encendido no alcanzaba (el enlazador se pasaba 12,8 KB). */
static EXT_RAM_BSS_ATTR struct {
    bool installed;
    uint8_t pkt[LIDAR_PKT_MAX];
    uint16_t pkt_len;
    uint16_t pkt_expect;
    bool pkt_ld19;
    uint16_t ld19_prev_sa;
    bool synced;
    local_lidar_point_t cur[LOCAL_MAP_MAX_POINTS];    /* vuelta en curso */
    size_t cur_n;
    local_lidar_point_t ready[LOCAL_MAP_MAX_POINTS];  /* ultima vuelta completa */
    size_t ready_n;
    bool ready_pending;
    uint64_t ready_t_us;
    uint32_t packets_ok, checksum_errors, revolutions, points, points_dropped;
    uint32_t raw_bytes;
    uint8_t raw_head[8];             /* primeros bytes crudos, para diagnosticar cableado y baudios */
} L;

static float s_cal_sign = (float)CONFIG_WRO_LIDAR_ANGLE_SIGN;
static float s_cal_offset_deg = (float)CONFIG_WRO_LIDAR_ANGLE_OFFSET_DEG;

static float wrap180(float deg)
{
    while (deg > 180.0f) deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

/* XOR de 16 bits del D6: 0x55AA, CT|LSN<<8, FSA, LSA y por muestra Si_L ^ (Si_H<<8 | Si_2nd). */
static bool checksum_ok(const uint8_t *p, uint8_t lsn)
{
    uint16_t cs = 0x55AAu;
    cs ^= (uint16_t)(p[2] | (p[3] << 8));
    cs ^= (uint16_t)(p[4] | (p[5] << 8));
    cs ^= (uint16_t)(p[6] | (p[7] << 8));
    for (uint8_t i = 0; i < lsn; ++i) {
        const uint8_t b = (uint8_t)(LIDAR_PREAMBLE + 3u * i);
        cs ^= p[b];
        cs ^= (uint16_t)((p[b + 2] << 8) | p[b + 1]);
    }
    return cs == (uint16_t)(p[8] | (p[9] << 8));
}

static void process_packet(const uint8_t *p, uint8_t lsn)
{
    const bool ring_start = (p[2] & 1u) != 0;
    if (ring_start) {
        if (L.synced && L.cur_n > 0) {
            memcpy(L.ready, L.cur, L.cur_n * sizeof L.cur[0]);
            L.ready_n = L.cur_n;
            L.ready_pending = true;
            L.ready_t_us = (uint64_t)esp_timer_get_time();
            ++L.revolutions;
        }
        L.cur_n = 0;
        L.synced = true;
    }
    if (!L.synced) return;               /* descartar hasta el primer inicio de vuelta */

    /* Angulos en centesimas de grado: (valor >> 1) * 100 / 64. */
    int32_t sa = ((int32_t)((p[4] | (p[5] << 8)) >> 1) * 100) / 64;
    int32_t ea = ((int32_t)((p[6] | (p[7] << 8)) >> 1) * 100) / 64;
    if (ea < sa) ea += 36000;
    const int32_t step = (lsn > 1) ? (ea - sa) / (lsn - 1) : 0;

    for (uint8_t i = 0; i < lsn; ++i) {
        const uint8_t b = (uint8_t)(LIDAR_PREAMBLE + 3u * i);
        const uint32_t dist_mm = (uint32_t)p[b + 2] * 64u + (uint32_t)(p[b + 1] >> 2);
        ++L.points;
        if (dist_mm == 0 || dist_mm > LIDAR_MAX_RANGE_MM) continue;   /* 0 = sin retorno */
        if (L.cur_n >= LOCAL_MAP_MAX_POINTS) { ++L.points_dropped; continue; }

        const int32_t a = (sa + step * (int32_t)i) % 36000;
        local_lidar_point_t *out = &L.cur[L.cur_n++];
        out->angle_deg = wrap180(s_cal_sign * ((float)a / 100.0f) + s_cal_offset_deg);
        out->distance_cm = (float)dist_mm / 10.0f;
        out->intensity = (float)p[b];
        out->valid = true;
        out->blind = false;
    }
}

/* Calibracion del angulo: angulo del robot = sentido * angulo del LiDAR + desfase (0 = frente, derecha positiva).
 * Los valores por defecto vienen de menuconfig; la calibracion guiada de la pagina web los guarda en NVS. */

void hw_lidar_calibration_get(float *sign, float *offset_deg)
{
    *sign = s_cal_sign;
    *offset_deg = s_cal_offset_deg;
}

void hw_lidar_calibration_set(float sign, float offset_deg)
{
    s_cal_sign = sign < 0.0f ? -1.0f : 1.0f;
    s_cal_offset_deg = wrap180(offset_deg);
    nvs_handle_t h;
    if (nvs_open("lidar_cal", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i8(h, "sign", (int8_t)s_cal_sign);
        nvs_set_i32(h, "off_c", (int32_t)lroundf(s_cal_offset_deg * 100.0f));
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "calibracion guardada: sentido %+d, desfase %.1f grados", (int)s_cal_sign, s_cal_offset_deg);
}

static void calibration_load(void)
{
    nvs_handle_t h;
    int8_t sign;
    int32_t off_c;
    if (nvs_open("lidar_cal", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_i8(h, "sign", &sign) == ESP_OK && nvs_get_i32(h, "off_c", &off_c) == ESP_OK) {
        s_cal_sign = sign < 0 ? -1.0f : 1.0f;
        s_cal_offset_deg = (float)off_c / 100.0f;
        ESP_LOGI(TAG, "calibracion cargada: sentido %+d, desfase %.1f grados", (int)s_cal_sign, s_cal_offset_deg);
    }
    nvs_close(h);
}

/* CRC8 estandar de LD19 / D500 (polinomio 0x4D). */
static const uint8_t LD19_CRC_TBL[256] = {
    0x00,0x4d,0x9a,0xd7,0x79,0x34,0xe3,0xae,0xf2,0xbf,0x68,0x25,0x8b,0xc6,0x11,0x5c,
    0xa9,0xe4,0x33,0x7e,0xd0,0x9d,0x4a,0x07,0x5b,0x16,0xc1,0x8c,0x22,0x6f,0xb8,0xf5,
    0x1f,0x52,0x85,0xc8,0x66,0x2b,0xfc,0xb1,0xed,0xa0,0x77,0x3a,0x94,0xd9,0x0e,0x43,
    0xb6,0xfb,0x2c,0x61,0xcf,0x82,0x55,0x18,0x44,0x09,0xde,0x93,0x3d,0x70,0xa7,0xea,
    0x3e,0x73,0xa4,0xe9,0x47,0x0a,0xdd,0x90,0xcc,0x81,0x56,0x1b,0xb5,0xf8,0x2f,0x62,
    0x97,0xda,0x0d,0x40,0xee,0xa3,0x74,0x39,0x65,0x28,0xff,0xb2,0x1c,0x51,0x86,0xcb,
    0x21,0x6c,0xbb,0xf6,0x58,0x15,0xc2,0x8f,0xd3,0x9e,0x49,0x04,0xaa,0xe7,0x30,0x7d,
    0x88,0xc5,0x12,0x5f,0xf1,0xbc,0x6b,0x26,0x7a,0x37,0xe0,0xad,0x03,0x4e,0x99,0xd4,
    0x7c,0x31,0xe6,0xab,0x05,0x48,0x9f,0xd2,0x8e,0xc3,0x14,0x59,0xf7,0xba,0x6d,0x20,
    0xd5,0x98,0x4f,0x02,0xac,0xe1,0x36,0x7b,0x27,0x6a,0xbd,0xf0,0x5e,0x13,0xc4,0x89,
    0x63,0x2e,0xf9,0xb4,0x1a,0x57,0x80,0xcd,0x91,0xdc,0x0b,0x46,0xe8,0xa5,0x72,0x3f,
    0xca,0x87,0x50,0x1d,0xb3,0xfe,0x29,0x64,0x38,0x75,0xa2,0xef,0x41,0x0c,0xdb,0x96,
    0x42,0x0f,0xd8,0x95,0x3b,0x76,0xa1,0xec,0xb0,0xfd,0x2a,0x67,0xc9,0x84,0x53,0x1e,
    0xeb,0xa6,0x71,0x3c,0x92,0xdf,0x08,0x45,0x19,0x54,0x83,0xce,0x60,0x2d,0xfa,0xb7,
    0x5d,0x10,0xc7,0x8a,0x24,0x69,0xbe,0xf3,0xaf,0xe2,0x35,0x78,0xd6,0x9b,0x4c,0x01,
    0xf4,0xb9,0x6e,0x23,0x8d,0xc0,0x17,0x5a,0x06,0x4b,0x9c,0xd1,0x7f,0x32,0xe5,0xa8
};

static bool ld19_crc_ok(const uint8_t *p)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < LD19_PKT_LEN - 1u; ++i) crc = LD19_CRC_TBL[(crc ^ p[i]) & 0xFFu];
    return crc == p[LD19_PKT_LEN - 1u];
}

static void process_ld19_packet(const uint8_t *p)
{
    const uint16_t sa = (uint16_t)(p[4] | (p[5] << 8));
    uint16_t ea = (uint16_t)(p[42] | (p[43] << 8));
    if (L.synced && sa < L.ld19_prev_sa && L.cur_n > 0) {
        memcpy(L.ready, L.cur, L.cur_n * sizeof L.cur[0]);
        L.ready_n = L.cur_n;
        L.ready_pending = true;
        L.ready_t_us = (uint64_t)esp_timer_get_time();
        ++L.revolutions;
        L.cur_n = 0;
    }
    L.synced = true;
    L.ld19_prev_sa = sa;
    int32_t span = (int32_t)ea - (int32_t)sa;
    if (span < 0) span += 36000;
    const int32_t step = span / (LD19_PTS - 1);
    for (uint8_t i = 0; i < LD19_PTS; ++i) {
        const uint8_t b = (uint8_t)(6u + 3u * i);
        const uint16_t dist_mm = (uint16_t)(p[b] | (p[b + 1] << 8));
        ++L.points;
        if (dist_mm == 0 || dist_mm > LIDAR_MAX_RANGE_MM) continue;
        if (L.cur_n >= LOCAL_MAP_MAX_POINTS) { ++L.points_dropped; continue; }
        const int32_t a = ((int32_t)sa + step * (int32_t)i) % 36000;
        local_lidar_point_t *out = &L.cur[L.cur_n++];
        out->angle_deg = wrap180(s_cal_sign * ((float)a / 100.0f) + s_cal_offset_deg);
        out->distance_cm = (float)dist_mm / 10.0f;
        out->intensity = (float)p[b + 2];
        out->valid = true;
        out->blind = false;
    }
}

/* Maquina de estados por bytes: soporta WitMotion D6 (AA 55) y LD19/D500 (54 2C). */
static void feed_byte(uint8_t b)
{
    if (L.pkt_len == 0) {
        if (b == LIDAR_HDR0 || b == LD19_HDR) {
            L.pkt[0] = b;
            L.pkt_len = 1;
            L.pkt_ld19 = (b == LD19_HDR);
        }
        return;
    }
    if (L.pkt_len == 1) {
        if (!L.pkt_ld19 && b == LIDAR_HDR1) { L.pkt[1] = b; L.pkt_len = 2; }
        else if (L.pkt_ld19 && b == LD19_VER_LEN) { L.pkt[1] = b; L.pkt_len = 2; L.pkt_expect = LD19_PKT_LEN; }
        else if (b == LIDAR_HDR0 || b == LD19_HDR) { L.pkt[0] = b; L.pkt_ld19 = (b == LD19_HDR); }
        else L.pkt_len = 0;
        return;
    }
    L.pkt[L.pkt_len++] = b;
    if (L.pkt_ld19) {
        if (L.pkt_len == LD19_PKT_LEN) {
            L.pkt_len = 0;
            if (ld19_crc_ok(L.pkt)) { ++L.packets_ok; process_ld19_packet(L.pkt); }
            else ++L.checksum_errors;
        }
        return;
    }
    if (L.pkt_len == 4) L.pkt_expect = (uint16_t)(LIDAR_PREAMBLE + 3u * L.pkt[3]);
    if (L.pkt_len == L.pkt_expect) {
        const uint8_t lsn = L.pkt[3];
        L.pkt_len = 0;
        if (checksum_ok(L.pkt, lsn)) {
            ++L.packets_ok;
            process_packet(L.pkt, lsn);
        } else {
            ++L.checksum_errors;         /* resincronizar en el siguiente AA 55 */
        }
    }
}

void hw_lidar_init(void)
{
    memset(&L, 0, sizeof L);
    calibration_load();
    if (CONFIG_WRO_LIDAR_RX_GPIO < 0) {
        ESP_LOGW(TAG, "sin LiDAR: WRO_LIDAR_RX_GPIO = -1");
        return;
    }
    const uart_port_t port = (uart_port_t)CONFIG_WRO_LIDAR_UART_NUM;
    const uart_config_t cfg = {
        .baud_rate = LIDAR_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(port, LIDAR_RX_BUF, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(port, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(port, UART_PIN_NO_CHANGE, CONFIG_WRO_LIDAR_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    L.installed = true;
    ESP_LOGI(TAG, "UART%d a %d baudios, RX en GPIO %d", (int)port, LIDAR_BAUD, CONFIG_WRO_LIDAR_RX_GPIO);
}

bool hw_lidar_poll_scan(void *ctx, local_lidar_point_t *points, size_t capacity, size_t *count, uint64_t *t_us)
{
    (void)ctx;
    if (!L.installed) return false;
    uint8_t chunk[256];
    int n;
    while ((n = uart_read_bytes((uart_port_t)CONFIG_WRO_LIDAR_UART_NUM, chunk, sizeof chunk, 0)) > 0) {
        for (int i = 0; i < n; ++i) {
            if (L.raw_bytes < sizeof L.raw_head) L.raw_head[L.raw_bytes] = chunk[i];
            ++L.raw_bytes;
            feed_byte(chunk[i]);
        }
    }
    if (!L.ready_pending) return false;
    const size_t n_out = L.ready_n < capacity ? L.ready_n : capacity;
    memcpy(points, L.ready, n_out * sizeof points[0]);
    *count = n_out;
    *t_us = L.ready_t_us;
    L.ready_pending = false;
    return true;
}

void hw_lidar_reset(void)
{
    if (!L.installed) return;
    uart_flush_input((uart_port_t)CONFIG_WRO_LIDAR_UART_NUM);
    L.pkt_len = 0;
    L.pkt_expect = 0;
    L.synced = false;
    L.cur_n = 0;
    L.ready_pending = false;
    L.packets_ok = L.checksum_errors = L.revolutions = L.points = L.points_dropped = 0;
    L.raw_bytes = 0;
}

void hw_lidar_raw(uint32_t *bytes, uint8_t head[8])
{
    *bytes = L.raw_bytes;
    memcpy(head, L.raw_head, sizeof L.raw_head);
}

void hw_lidar_stats(uint32_t *packets_ok, uint32_t *checksum_errors, uint32_t *revolutions, uint32_t *points,
                    uint32_t *points_dropped)
{
    *packets_ok = L.packets_ok;
    *checksum_errors = L.checksum_errors;
    *revolutions = L.revolutions;
    *points = L.points;
    *points_dropped = L.points_dropped;
}
