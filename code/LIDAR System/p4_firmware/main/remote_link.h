#ifndef REMOTE_LINK_H
#define REMOTE_LINK_H

#include <stdbool.h>
#include <stddef.h>

/* Depuracion a distancia: Wi-Fi por el ESP32-C6 de la placa (ESP-Hosted, SDIO), logs en vivo hacia
 * el PC (remoto/servidor.py, a traves de un tunel de Cloudflare) y carga de firmware (OTA).
 * Llamar despues de nvs_flash_init() y antes del resto del hardware. No bloquea. */
void remote_link_start(void);

/* Envia texto al PC ademas de lo que ya sale por ESP_LOG (que se captura solo). */
void remote_link_write(const char *s, size_t n);

/* true mientras se graba un firmware nuevo: el robot debe quedarse parado. */
bool remote_link_ota_busy(void);

#endif
