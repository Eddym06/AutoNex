/* Recepcion de la tabla de la camara por ESP-NOW.
 *
 * La camara del ESP32-S3-CAM emite la tabla de sensores (shared/sensor_table_protocol.h) por
 * ESP-NOW en el canal 6, a broadcast. Aqui solo se escucha y lo recibido se mete en el mismo
 * buffer que usaba el enlace por UART, asi que el resto del firmware (decodificador, mision y
 * cam_ok/cam_bytes de $T) no se entera de por donde llego.
 */
#pragma once

/* Arranca WiFi en STA (si no estaba), fija el canal y se pone a escuchar ESP-NOW.
 * Se puede llamar siempre: si algo falla lo deja dicho por el log y sigue. */
void hw_espnow_init(void);

/* Contadores para diagnostico (paquetes validos, bytes y descartados). */
void hw_espnow_stats(uint32_t *paquetes, uint32_t *bytes, uint32_t *descartados);
