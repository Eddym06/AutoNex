#include "hw_steering.h"

#include <math.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "wro_config.h"
#include "scs_protocol.h"
#include "steering_cal.h"

/* Con la camara por UART no hay CAM_I2C ni CAM_USB: ESP-IDF no define las opciones apagadas. */
#ifndef CONFIG_WRO_CAM_I2C
#define CONFIG_WRO_CAM_I2C 0
#endif
#ifndef CONFIG_WRO_CAM_USB
#define CONFIG_WRO_CAM_USB 0
#endif

/* SCSCL: comandos seriales de FEETECH; el modulo convierte TX/RX en bus TTL. */
#define SCS_PING 0x01
#define SCS_READ 0x02
#define SCS_WRITE 0x03
#define SCS_TORQUE_ENABLE 40
#define SCS_GOAL_POSITION 42
#define SCS_PRESENT_POSITION 56
#define SCS_TIMEOUT_US 30000

static bool ready;
static const char *TAG = "steering_scs";

/* Acepta solo un status valido del ID configurado. Descarta eco del modulo,
 * paquetes ajenos, respuestas truncadas, checksum incorrecto y errores del servo. */
static bool status_ok(uart_port_t port)
{
    uint8_t b;
    scs_parser_t parser = {0};
    const int64_t deadline = esp_timer_get_time() + SCS_TIMEOUT_US;
    while (esp_timer_get_time() < deadline) {
        if (uart_read_bytes(port, &b, 1, 1) == 1 &&
            scs_status_byte(&parser, b, CONFIG_WRO_SERVO_ID)) return true;
    }
    return false;
}

static bool transact(uint8_t instruction, const uint8_t *params, int count)
{
    const uart_port_t port = (uart_port_t)CONFIG_WRO_SERVO_UART_NUM;
    uint8_t pkt[16];
    const size_t len = scs_packet(pkt, sizeof pkt, CONFIG_WRO_SERVO_ID,
                                  instruction, params, (size_t)count);
    if (!len) return false;
    uart_flush_input(port);
    if (uart_write_bytes(port, pkt, len) != (int)len ||
        uart_wait_tx_done(port, pdMS_TO_TICKS(30) + 1) != ESP_OK) return false;
    return status_ok(port);
}

static bool pin_conflict(int pin)
{
    return pin == CONFIG_WRO_LIDAR_RX_GPIO || pin == CONFIG_WRO_IMU_SDA_GPIO ||
        pin == CONFIG_WRO_IMU_SCL_GPIO || pin == CONFIG_WRO_MOTOR_EN_GPIO ||
        pin == CONFIG_WRO_MOTOR_IN1_GPIO || pin == CONFIG_WRO_MOTOR_IN2_GPIO ||
        pin == CONFIG_WRO_MOTOR_IN3_GPIO || pin == CONFIG_WRO_MOTOR_IN4_GPIO ||
        pin == CONFIG_WRO_AXLE_ENCODER_A_GPIO || pin == CONFIG_WRO_AXLE_ENCODER_B_GPIO ||
        pin == CONFIG_WRO_START_GPIO ||
        (!CONFIG_WRO_CAM_USB && (pin == CONFIG_WRO_CAM_UART_TX_GPIO || pin == CONFIG_WRO_CAM_UART_RX_GPIO));
}

/* true si la zona muerta deja recorrido util hacia ese extremo. */
static bool span_ok(int center, int end, int deadband)
{
    if (deadband < 0 || end == center) return false;
    const int dir = end > center ? 1 : -1;
    return (end - (center + dir * deadband)) * dir > 0;
}

static bool read_present_pos(uint16_t *pos)
{
    const uart_port_t port = (uart_port_t)CONFIG_WRO_SERVO_UART_NUM;
    const uint8_t params[] = {SCS_PRESENT_POSITION, 2};
    uint8_t pkt[16];
    const size_t len = scs_packet(pkt, sizeof pkt, CONFIG_WRO_SERVO_ID, SCS_READ, params, sizeof params);
    if (!len) return false;
    uart_flush_input(port);
    if (uart_write_bytes(port, pkt, len) != (int)len ||
        uart_wait_tx_done(port, pdMS_TO_TICKS(30) + 1) != ESP_OK) return false;
    uint8_t b, frame[16];
    size_t cnt = 0;
    const int64_t deadline = esp_timer_get_time() + SCS_TIMEOUT_US;
    while (esp_timer_get_time() < deadline) {
        if (uart_read_bytes(port, &b, 1, 1) != 1) continue;
        if (cnt == 0 && b != 0xff) continue;
        if (cnt == 1 && b != 0xff) { cnt = 0; continue; }
        frame[cnt++] = b;
        if (cnt == 4 && frame[3] != 4) { cnt = 0; continue; }   /* ignora eco o tramas de otra longitud */
        if (cnt == 8) {
            unsigned sum = 0;
            for (size_t i = 2; i < 8; ++i) sum += frame[i];
            if (frame[2] == CONFIG_WRO_SERVO_ID && frame[4] == 0 && (sum & 0xff) == 0xff) {
                *pos = (uint16_t)((frame[5] << 8) | frame[6]);
                return true;
            }
            cnt = 0;
        }
    }
    return false;
}

static void scs_cal_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint16_t pos = 0;
        if (read_present_pos(&pos))
            ESP_LOGI(TAG, "SCS CAL: pos=%u (mueve ruedas a centro, izq y der)", (unsigned)pos);
        else
            ESP_LOGW(TAG, "SCS CAL: sin lectura de posicion (ID %d)", CONFIG_WRO_SERVO_ID);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

bool hw_steering_init(void)
{
    const int l = CONFIG_WRO_SERVO_LEFT_POS, c = CONFIG_WRO_SERVO_CENTER_POS, r = CONFIG_WRO_SERVO_RIGHT_POS;
    const int tx = CONFIG_WRO_SERVO_TX_GPIO, rx = CONFIG_WRO_SERVO_RX_GPIO;
    const uart_port_t port = (uart_port_t)CONFIG_WRO_SERVO_UART_NUM;
    ready = false;
    if (!CONFIG_WRO_ACKERMANN_HW_CONFIGURED || tx < 0 || rx < 0 || tx == rx ||
        pin_conflict(tx) || pin_conflict(rx) || port == UART_NUM_0 ||
        port == CONFIG_WRO_LIDAR_UART_NUM ||
        (!CONFIG_WRO_CAM_USB && !CONFIG_WRO_CAM_I2C && port == (uart_port_t)CONFIG_WRO_CAM_UART_NUM)) {
        ESP_LOGW(TAG, "UART/pines sin configurar: traccion bloqueada");
        return false;
    }
    const uart_config_t cfg = {.baud_rate = CONFIG_WRO_SERVO_BAUD, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    if (uart_driver_install(port, 512, 0, 0, NULL, 0) != ESP_OK) return false;
    if (uart_param_config(port, &cfg) != ESP_OK ||
        uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(port); return false;
    }
    if (!transact(SCS_PING, NULL, 0)) {
        ESP_LOGE(TAG, "servo ID %d sin respuesta al PING (UART%d TX=%d RX=%d, %d baud); traccion bloqueada",
                 CONFIG_WRO_SERVO_ID, (int)port, tx, rx, CONFIG_WRO_SERVO_BAUD);
        uart_driver_delete(port); return false;
    }
    if (l < 0 || c < 0 || r < 0 || !((l < c && c < r) || (r < c && c < l)) ||
        !span_ok(c, l, CONFIG_WRO_SERVO_LEFT_DEADBAND) || !span_ok(c, r, CONFIG_WRO_SERVO_RIGHT_DEADBAND) ||
        CONFIG_WRO_SERVO_LEFT_DEG <= 0 || CONFIG_WRO_SERVO_LEFT_DEG >= 90 ||
        CONFIG_WRO_SERVO_RIGHT_DEG <= 0 || CONFIG_WRO_SERVO_RIGHT_DEG >= 90) {
        const uint8_t off[] = {SCS_TORQUE_ENABLE, 0};
        (void)transact(SCS_WRITE, off, sizeof off);
        ESP_LOGW(TAG, "SCS ID %d responde al PING! Falta calibrar limites: torque apagado para medir", CONFIG_WRO_SERVO_ID);
        xTaskCreate(scs_cal_task, "scs_cal", 3072, NULL, 2, NULL);
        return false;
    }
    ready = true;
    ESP_LOGI(TAG, "SCS ID %d UART%d TX=%d RX=%d", CONFIG_WRO_SERVO_ID, (int)port, tx, rx);
    return true;
}

bool hw_steering_ready(void) { return ready; }

bool hw_steering_read(uint16_t *pos_out, float *degrees)
{
    if (!ready) return false;
    uint16_t pos = 0;
    if (!read_present_pos(&pos)) return false;
    /* Inversa del mapeo: se descuenta la zona muerta de cada lado, asi que dentro de ella la
     * rueda se lee a 0 grados (el servo se mueve pero la rueda todavia no). */
    const int c = CONFIG_WRO_SERVO_CENTER_POS;
    const int l = CONFIG_WRO_SERVO_LEFT_POS, r = CONFIG_WRO_SERVO_RIGHT_POS;
    const int rdir = r > c ? 1 : -1, ldir = l > c ? 1 : -1;
    const int rstart = c + rdir * CONFIG_WRO_SERVO_RIGHT_DEADBAND;
    const int lstart = c + ldir * CONFIG_WRO_SERVO_LEFT_DEADBAND;
    float deg = 0.0f;
    if (((int)pos - c) * rdir >= 0) {
        if (((int)pos - rstart) * rdir > 0)
            deg = fabsf((float)((int)pos - rstart) / (float)(r - rstart)) * (float)CONFIG_WRO_SERVO_RIGHT_DEG;
    } else if (((int)pos - lstart) * ldir > 0) {
        deg = -fabsf((float)((int)pos - lstart) / (float)(l - lstart)) * (float)CONFIG_WRO_SERVO_LEFT_DEG;
    }
    if (pos_out) *pos_out = pos;
    if (degrees) *degrees = deg;
    return true;
}

void hw_steering_set(float degrees)
{
    if (!ready) return;
    if (!isfinite(degrees)) degrees = 0.0f;
    uint16_t pos;
    if (!scs_steering_position(degrees, CONFIG_WRO_SERVO_LEFT_DEG, CONFIG_WRO_SERVO_RIGHT_DEG,
                               CONFIG_WRO_SERVO_LEFT_POS, CONFIG_WRO_SERVO_CENTER_POS,
                               CONFIG_WRO_SERVO_RIGHT_POS, CONFIG_WRO_SERVO_LEFT_DEADBAND,
                               CONFIG_WRO_SERVO_RIGHT_DEADBAND, &pos)) { ready = false; return; }
    /* SCSCL envia las palabras de 16 bits con byte alto primero. Tiempo y velocidad 0. */
    const uint8_t data[] = {SCS_GOAL_POSITION, (uint8_t)(pos >> 8), (uint8_t)pos, 0, 0, 0, 0};
    if (!transact(SCS_WRITE, data, sizeof data)) {
        ready = false;
        ESP_LOGE(TAG, "fallo de comunicacion o error del servo: traccion bloqueada hasta reiniciar");
    }
}
