/*
 * Banco de direccion AutoNex — firmware del ESP32-S3 (cerebro del coche).
 *
 * Mueve SOLO el servo de direccion SCS0009 y publica su posicion REAL por el USB nativo
 * (USB-Serial-JTAG). No arranca motores ni navegacion: con este firmware el coche se queda
 * quieto en el piso y el mecanismo trabaja con la carga real.
 *
 * La posicion la devuelve el propio servo (registro PRESENT_POSITION): 1024 pasos por vuelta,
 * es decir 1 unidad = 360/1024 = 0,3516 grados. Ese es el limite de resolucion del banco;
 * la pagina web convierte unidades a grados y a geometria de la rueda.
 *
 * Protocolo ASCII por el USB (una orden por linea terminada en '\n'):
 *
 *   M <pos> [vel]    ir a la posicion SCS 0..1023 (vel en unidades/s, 0 = maxima)
 *   D <delta> [vel]  sumar delta unidades al objetivo (las flechas de la web)
 *   N                sincronizar el objetivo con la posicion real, sin mover el servo
 *   E <0|1>          par del servo (torque). Al arrancar queda APAGADO para centrar a mano
 *   R <hz>           ritmo de las lineas de estado (0..100; 0 = no emitir)
 *   V <vel>          velocidad de los proximos movimientos (0 = maxima)
 *   Q                informacion de la placa y de los pines
 *   X                emergencia: apaga el par (el servo queda libre)
 *
 * Respuestas:
 *   S <pos> <objetivo> <vel_real> <carga> <par> <errores>
 *   # <texto>        informacion (arranque, INFO, errores)
 *
 * pos = -1 significa que el servo no contesto a la lectura en ese momento. La web lo muestra
 * como "sin servo" y no deja mover a ciegas.
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

/* Registros del SCS0009 (familia SCSCL de FEETECH). */
#define SCS_PING             0x01
#define SCS_READ             0x02
#define SCS_WRITE            0x03
#define SCS_TORQUE_ENABLE    40
#define SCS_GOAL_POSITION    42
#define SCS_PRESENT_POSITION 56
#define SCS_PRESENT_SPEED    58
#define SCS_PRESENT_LOAD     60

#define SCS_TIMEOUT_US       30000
#define SCS_ACK_TIMEOUT_US   30000
#define FW_VERSION           1

static const char *TAG = "bench";
static const uart_port_t s_port = (uart_port_t)CONFIG_BENCH_SERVO_UART_NUM;
static const int s_pos_min = CONFIG_BENCH_POS_MIN;
static const int s_pos_max = CONFIG_BENCH_POS_MAX;

/* Estado compartido entre la tarea de consola y la del servo. Son enteros alineados: en el
 * Xtensa una lectura/escritura de 32 bits es atomica, y el mutex solo protege el "leer y
 * sumar" de la orden D. */
static SemaphoreHandle_t s_lock;
static volatile int s_target = -1;          /* -1 = aun sin sincronizar con la posicion real */
static volatile int s_goal_speed = CONFIG_BENCH_SERVO_SPEED;
static volatile int s_torque = 0;
static volatile int s_rate_hz = 25;
static volatile bool s_resync = true;

/* ------------------------------------------------------------------------------------------ */
/* SCS0009                                                                                     */
/* ------------------------------------------------------------------------------------------ */

typedef struct {
    uint8_t buf[32];
    size_t count;
    size_t expected;
    uint8_t len;
    uint8_t error;
    uint8_t data[24];
} scs_rx_t;

/* Paquete de salida: FF FF ID LEN INST [params] CHK. Los 16 bits van con el byte alto primero. */
static size_t scs_packet(uint8_t *out, size_t cap, uint8_t id, uint8_t instruction,
                         const uint8_t *params, size_t n)
{
    if (!out || id > 253 || n > 250 || cap < n + 6 || (n && !params)) return 0;
    out[0] = 0xFF;
    out[1] = 0xFF;
    out[2] = id;
    out[3] = (uint8_t)(n + 2);
    out[4] = instruction;
    unsigned sum = out[2] + out[3] + out[4];
    for (size_t i = 0; i < n; ++i) {
        out[5 + i] = params[i];
        sum += params[i];
    }
    out[5 + n] = (uint8_t)~sum;
    return n + 6;
}

/* Alimenta el parser byte a byte. Devuelve true cuando se cierra una trama valida. */
static bool scs_feed(scs_rx_t *r, uint8_t b)
{
    if (!r) return false;
    if (r->count == 0 && b != 0xFF) return false;
    if (r->count == 1 && b != 0xFF) {
        r->count = 0;
        return false;
    }
    r->buf[r->count++] = b;
    if (r->count == 4) {
        const uint8_t len = r->buf[3];
        /* LEN incluye el byte de error y el checksum: los datos son len-2 y tienen que caber
         * en data[] (una trama mas larga se descarta, no se desborda nada). */
        if (len < 2 || len - 2 > sizeof r->data || (size_t)len + 4 > sizeof r->buf) {
            r->count = 0;
            return false;
        }
        r->expected = (size_t)len + 4;
    }
    if (r->expected && r->count == r->expected) {
        unsigned sum = 0;
        for (size_t i = 2; i < r->count; ++i) sum += r->buf[i];
        const bool ok = r->buf[2] == CONFIG_BENCH_SERVO_ID && (sum & 0xFF) == 0xFF;
        if (ok) {
            r->len = r->buf[3];
            r->error = r->buf[4];
            memcpy(r->data, &r->buf[5], (size_t)r->len - 2);
        }
        r->count = 0;
        r->expected = 0;
        return ok;
    }
    return false;
}

/* Espera una trama valida del ID configurado y sin error del servo. */
static bool scs_wait_status(uint8_t *data, size_t want, int64_t timeout_us)
{
    scs_rx_t rx = {0};
    uint8_t b;
    const int64_t deadline = esp_timer_get_time() + timeout_us;
    while (esp_timer_get_time() < deadline) {
        if (uart_read_bytes(s_port, &b, 1, 1) != 1) continue;
        if (!scs_feed(&rx, b)) continue;
        if (rx.error != 0) return false;
        if (want && rx.len - 2 < want) return false;
        if (data && want) memcpy(data, rx.data, want);
        return true;
    }
    return false;
}

static bool scs_transact(uint8_t instruction, const uint8_t *params, size_t n,
                         uint8_t *data, size_t want)
{
    uint8_t pkt[16];
    const size_t len = scs_packet(pkt, sizeof pkt, CONFIG_BENCH_SERVO_ID, instruction, params, n);
    if (!len) return false;
    uart_flush_input(s_port);
    if (uart_write_bytes(s_port, pkt, len) != (int)len) return false;
    if (uart_wait_tx_done(s_port, pdMS_TO_TICKS(30) + 1) != ESP_OK) return false;
    return scs_wait_status(data, want, instruction == SCS_WRITE ? SCS_ACK_TIMEOUT_US : SCS_TIMEOUT_US);
}

static bool scs_write_reg(uint8_t reg, const uint8_t *data, size_t n)
{
    uint8_t params[12];
    if (!data || n == 0 || n > sizeof params - 1) return false;
    params[0] = reg;
    memcpy(&params[1], data, n);
    return scs_transact(SCS_WRITE, params, n + 1, NULL, 0);
}

static bool scs_read_reg(uint8_t reg, uint8_t *out, size_t n)
{
    const uint8_t params[] = {reg, (uint8_t)n};
    return scs_transact(SCS_READ, params, sizeof params, out, n);
}

static int clamp_pos(long v)
{
    if (v < s_pos_min) return s_pos_min;
    if (v > s_pos_max) return s_pos_max;
    return (int)v;
}

/* ------------------------------------------------------------------------------------------ */
/* Salida por USB                                                                             */
/* ------------------------------------------------------------------------------------------ */

static void emit_line(const char *fmt, ...)
{
    if (!usb_serial_jtag_is_connected()) return;
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    /* Escritura SIN bloquear: si el host no esta leyendo, la linea se descarta y el bucle
     * del servo (que es el que manda el estado) no se queda esperando al USB. */
    (void)usb_serial_jtag_write_bytes(buf, (size_t)n, 0);
}

/* ------------------------------------------------------------------------------------------ */
/* Tarea del servo: unica que toca la UART                                                    */
/* ------------------------------------------------------------------------------------------ */

static void servo_task(void *arg)
{
    (void)arg;

    int pos = -1, cur_speed = 0, load = 0, errs = 0;
    int applied_target = INT32_MIN, applied_speed = -1, applied_torque = -1;
    int64_t last_read = -1000000, last_write = -1000000, last_emit = -1000000, last_torque = -1000000;
    const int64_t read_period_us = 20000;   /* 50 Hz de lectura real */

    for (;;) {
        const int64_t now = esp_timer_get_time();

        /* Sincronizar el objetivo con la posicion real (sin mover nada). */
        if (s_resync) {
            if (pos >= 0) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_target = pos;
                xSemaphoreGive(s_lock);
                applied_target = INT32_MIN;
                s_resync = false;
            }
        }

        /* Par: al cambiarlo hay que reescribir el objetivo cuando se vuelva a activar.
         * Si la escritura falla se reintenta cada 250 ms, no en bucle. */
        const int torque = s_torque;
        if (torque != applied_torque && now - last_torque >= 250000) {
            const uint8_t v = torque ? 1 : 0;
            if (scs_write_reg(SCS_TORQUE_ENABLE, &v, 1)) {
                applied_torque = torque;
                applied_target = INT32_MIN;
            }
            last_torque = now;
        }

        /* Leer posicion, velocidad y carga reales. Si el servo no acepta la lectura de
         * 6 bytes, se vuelve a la lectura de 2 bytes (solo posicion). */
        if (now - last_read >= read_period_us) {
            uint8_t d[6];
            if (scs_read_reg(SCS_PRESENT_POSITION, d, sizeof d)) {
                pos = (int)((d[0] << 8) | d[1]);
                const unsigned rs = (unsigned)((d[2] << 8) | d[3]);
                const unsigned rl = (unsigned)((d[4] << 8) | d[5]);
                cur_speed = (rs & 0x400) ? -(int)(rs & 0x3FF) : (int)rs;
                load = (rl & 0x400) ? -(int)(rl & 0x3FF) : (int)rl;
                errs = 0;
            } else {
                uint8_t p2[2];
                if (scs_read_reg(SCS_PRESENT_POSITION, p2, sizeof p2)) {
                    pos = (int)((p2[0] << 8) | p2[1]);
                    cur_speed = 0;
                    load = 0;
                    errs = 0;
                } else {
                    if (errs < 999) errs++;
                    pos = -1;
                }
            }
            last_read = now;
        }

        /* Objetivo: solo se reescribe si cambia, o cada 250 ms como recordatorio. */
        const int target = s_target;
        const int speed = s_goal_speed;
        if (torque && target >= 0) {
            if (target != applied_target || speed != applied_speed || now - last_write >= 250000) {
                const uint8_t d[6] = {(uint8_t)((unsigned)target >> 8), (uint8_t)((unsigned)target & 0xFF),
                                      0, 0, (uint8_t)((unsigned)speed >> 8), (uint8_t)((unsigned)speed & 0xFF)};
                if (scs_write_reg(SCS_GOAL_POSITION, d, sizeof d)) {
                    applied_target = target;
                    applied_speed = speed;
                } else {
                    if (errs < 999) errs++;
                    applied_target = target;   /* reintenta en el recordatorio, no en bucle */
                }
                last_write = now;
            }
        }

        /* Lineas de estado. */
        const int rate = s_rate_hz;
        if (rate > 0 && now - last_emit >= 1000000 / rate) {
            emit_line("S %d %d %d %d %d %d\n", pos, target, cur_speed, load, torque, errs);
            last_emit = now;
        }

        vTaskDelay(1);
    }
}

/* ------------------------------------------------------------------------------------------ */
/* Consola: ordenes ASCII                                                                     */
/* ------------------------------------------------------------------------------------------ */

static int parse_int(const char *s, int fallback)
{
    if (!s || !*s) return fallback;
    char *end = NULL;
    const long v = strtol(s, &end, 10);
    if (end == s) return fallback;
    return (int)v;
}

static void set_target(long v, int speed)
{
    if (speed >= 0) {
        if (speed > 3400) speed = 3400;
        s_goal_speed = speed;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_target = clamp_pos(v);
    s_resync = false;   /* una orden explicita manda sobre un N pendiente */
    xSemaphoreGive(s_lock);
}

static void handle_line(char *line)
{
    char *save = NULL;
    char *cmd = strtok_r(line, " \t", &save);
    if (!cmd) return;

    if (!strcmp(cmd, "Q")) {
        emit_line("# INFO fw=%d id=%d uart=%d tx=%d rx=%d baud=%d min=%d max=%d\n",
                  FW_VERSION, CONFIG_BENCH_SERVO_ID, (int)s_port, CONFIG_BENCH_SERVO_TX_GPIO,
                  CONFIG_BENCH_SERVO_RX_GPIO, CONFIG_BENCH_SERVO_BAUD, s_pos_min, s_pos_max);
    } else if (!strcmp(cmd, "M")) {
        const int p = parse_int(strtok_r(NULL, " \t", &save), s_target);
        set_target(p, parse_int(strtok_r(NULL, " \t", &save), -1));
    } else if (!strcmp(cmd, "D")) {
        const int d = parse_int(strtok_r(NULL, " \t", &save), 0);
        if (s_target >= 0) set_target((long)s_target + d, parse_int(strtok_r(NULL, " \t", &save), -1));
    } else if (!strcmp(cmd, "N")) {
        s_resync = true;
    } else if (!strcmp(cmd, "E")) {
        s_torque = parse_int(strtok_r(NULL, " \t", &save), 0) ? 1 : 0;
    } else if (!strcmp(cmd, "R")) {
        int hz = parse_int(strtok_r(NULL, " \t", &save), 25);
        if (hz < 0) hz = 0;
        if (hz > 100) hz = 100;
        s_rate_hz = hz;
    } else if (!strcmp(cmd, "V")) {
        int v = parse_int(strtok_r(NULL, " \t", &save), 0);
        if (v < 0) v = 0;
        if (v > 3400) v = 3400;
        s_goal_speed = v;
    } else if (!strcmp(cmd, "X")) {
        s_torque = 0;
    } else {
        emit_line("# ERR comando? %s\n", cmd);
    }
}

static void console_task(void *arg)
{
    (void)arg;
    char line[96];
    size_t n = 0;

    for (;;) {
        uint8_t ch;
        if (usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(20)) != 1) continue;
        if (ch == '\n' || ch == '\r') {
            if (n) {
                line[n] = '\0';
                n = 0;
                handle_line(line);
            }
        } else if (n < sizeof line - 1) {
            line[n++] = (char)ch;
        }
    }
}

/* ------------------------------------------------------------------------------------------ */
/* Arranque                                                                                   */
/* ------------------------------------------------------------------------------------------ */

static bool servo_init(void)
{
    const int tx = CONFIG_BENCH_SERVO_TX_GPIO;
    const int rx = CONFIG_BENCH_SERVO_RX_GPIO;

    if (tx < 0 || rx < 0 || tx == rx || s_port == UART_NUM_0) {
        emit_line("# ERR pines/UART del servo mal configurados\n");
        return false;
    }
    const uart_config_t cfg = {
        .baud_rate = CONFIG_BENCH_SERVO_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(s_port, 1024, 0, 0, NULL, 0) != ESP_OK) return false;
    if (uart_param_config(s_port, &cfg) != ESP_OK ||
        uart_set_pin(s_port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(s_port);
        return false;
    }

    /* PING para comprobar que el servo esta en el bus. */
    bool alive = false;
    for (int i = 0; i < 3 && !alive; ++i) alive = scs_transact(SCS_PING, NULL, 0, NULL, 0);
    if (!alive) {
        ESP_LOGE(TAG, "SCS id %d no contesta (UART%d TX=%d RX=%d %d baud)",
                 CONFIG_BENCH_SERVO_ID, (int)s_port, tx, rx, CONFIG_BENCH_SERVO_BAUD);
        emit_line("# ERR servo sin respuesta id=%d uart=%d tx=%d rx=%d baud=%d\n",
                  CONFIG_BENCH_SERVO_ID, (int)s_port, tx, rx, CONFIG_BENCH_SERVO_BAUD);
        return true;   /* deja el puerto montado: la web puede seguir intentando */
    }

    /* Par apagado: el usuario centra las ruedas a mano antes de pulsar Zero. */
    const uint8_t off = 0;
    (void)scs_write_reg(SCS_TORQUE_ENABLE, &off, 1);
    s_torque = 0;

    uint8_t d[6];
    if (scs_read_reg(SCS_PRESENT_POSITION, d, sizeof d)) {
        const int pos = (int)((d[0] << 8) | d[1]);
        s_target = pos;
        s_resync = false;
        ESP_LOGI(TAG, "SCS id %d listo, posicion %d", CONFIG_BENCH_SERVO_ID, pos);
        emit_line("# SERVO OK id=%d pos=%d\n", CONFIG_BENCH_SERVO_ID, pos);
    } else {
        ESP_LOGW(TAG, "SCS id %d contesta al PING pero no a la lectura", CONFIG_BENCH_SERVO_ID);
        emit_line("# ERR servo sin lectura de posicion\n");
    }
    return true;
}

void app_main(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        ESP_LOGE(TAG, "sin memoria para el mutex");
        return;
    }

    /* La consola USB-Serial-JTAG ya instala el driver; si no, lo instalamos aqui.
     * El error ESP_ERR_INVALID_STATE solo significa que ya estaba montado. */
    usb_serial_jtag_driver_config_t usb_cfg = {
        .tx_buffer_size = 1024,
        .rx_buffer_size = 512,
    };
    (void)usb_serial_jtag_driver_install(&usb_cfg);

    emit_line("# BENCH fw=%d servo=SCS0009 id=%d uart=%d tx=%d rx=%d baud=%d\n",
              FW_VERSION, CONFIG_BENCH_SERVO_ID, (int)s_port, CONFIG_BENCH_SERVO_TX_GPIO,
              CONFIG_BENCH_SERVO_RX_GPIO, CONFIG_BENCH_SERVO_BAUD);

    if (!servo_init()) {
        ESP_LOGE(TAG, "no se pudo montar la UART del servo");
        emit_line("# ERR no se pudo montar la UART del servo\n");
    }

    xTaskCreate(servo_task, "servo", 4096, NULL, 10, NULL);
    xTaskCreate(console_task, "console", 4096, NULL, 8, NULL);
}
