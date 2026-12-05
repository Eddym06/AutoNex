#include "hw_steering.h"

#include <math.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"
#include "wro_config.h"
#include "scs_protocol.h"

/* SCSCL: comandos seriales de FEETECH; el modulo convierte TX/RX en bus TTL. */
#define SCS_PING 0x01
#define SCS_WRITE 0x03
#define SCS_GOAL_POSITION 42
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

bool hw_steering_init(void)
{
    const int l = CONFIG_WRO_SERVO_LEFT_POS, c = CONFIG_WRO_SERVO_CENTER_POS, r = CONFIG_WRO_SERVO_RIGHT_POS;
    const int tx = CONFIG_WRO_SERVO_TX_GPIO, rx = CONFIG_WRO_SERVO_RX_GPIO;
    const uart_port_t port = (uart_port_t)CONFIG_WRO_SERVO_UART_NUM;
    ready = false;
    if (!CONFIG_WRO_ACKERMANN_HW_CONFIGURED || tx < 0 || rx < 0 || tx == rx ||
        pin_conflict(tx) || pin_conflict(rx) || port == UART_NUM_0 ||
        port == CONFIG_WRO_LIDAR_UART_NUM || (!CONFIG_WRO_CAM_USB && port == UART_NUM_2) ||
        l < 0 || c < 0 || r < 0 || !((l < c && c < r) || (r < c && c < l)) ||
        CONFIG_WRO_SERVO_LEFT_DEG <= 0 || CONFIG_WRO_SERVO_LEFT_DEG >= 90 ||
        CONFIG_WRO_SERVO_RIGHT_DEG <= 0 || CONFIG_WRO_SERVO_RIGHT_DEG >= 90) {
        ESP_LOGW(TAG, "UART/pines o limites sin configurar: traccion bloqueada");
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
        ESP_LOGE(TAG, "servo sin respuesta valida; traccion bloqueada");
        uart_driver_delete(port); return false;
    }
    ready = true;
    ESP_LOGI(TAG, "SCS ID %d UART%d TX=%d RX=%d", CONFIG_WRO_SERVO_ID, (int)port, tx, rx);
    return true;
}

bool hw_steering_ready(void) { return ready; }

void hw_steering_set(float degrees)
{
    if (!ready) return;
    if (!isfinite(degrees)) degrees = 0.0f;
    uint16_t pos;
    if (!scs_steering_position(degrees, CONFIG_WRO_SERVO_LEFT_DEG, CONFIG_WRO_SERVO_RIGHT_DEG,
                               CONFIG_WRO_SERVO_LEFT_POS, CONFIG_WRO_SERVO_CENTER_POS,
                               CONFIG_WRO_SERVO_RIGHT_POS, &pos)) { ready = false; return; }
    /* SCSCL envia las palabras de 16 bits con byte alto primero. Tiempo y velocidad 0. */
    const uint8_t data[] = {SCS_GOAL_POSITION, (uint8_t)(pos >> 8), (uint8_t)pos, 0, 0, 0, 0};
    if (!transact(SCS_WRITE, data, sizeof data)) {
        ready = false;
        ESP_LOGE(TAG, "fallo de comunicacion o error del servo: traccion bloqueada hasta reiniciar");
    }
}
