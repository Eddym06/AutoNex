/* Recepcion de la tabla de la camara por ESP-NOW (canal 6, broadcast).
 *
 * Se llama desde app_main despues de hw_camera_init(): lo que llega se inyecta en el ring de la
 * camara con hw_camera_feed(), de modo que el decodificador de la tabla y los contadores de $T
 * (cam_ok, cam_bytes) funcionan igual que con el enlace por cable.
 */
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "hw_camera.h"
#include "hw_espnow.h"
#include "sensor_table_protocol.h"

#define TAG "espnow"
#define ESPNOW_CANAL 6            /* el mismo en el que emite el SoftAP de la camara */

static volatile uint32_t s_paquetes, s_bytes, s_descartados;

static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    /* La tabla empieza por A5 5A y lleva la version: se descarta lo que no lo parezca. */
    if (!data || len < 4 || data[0] != WRO_TABLE_MAGIC_0 || data[1] != WRO_TABLE_MAGIC_1 ||
        data[2] != WRO_TABLE_VERSION) {
        ++s_descartados;
        return;
    }
    ++s_paquetes;
    s_bytes += (uint32_t)len;
    hw_camera_feed(data, (size_t)len);
}

void hw_espnow_init(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        (void)nvs_flash_erase();
        e = nvs_flash_init();
    }
    if (e != ESP_OK) ESP_LOGW(TAG, "NVS: %s", esp_err_to_name(e));

    if (esp_netif_init() != ESP_OK) ESP_LOGD(TAG, "netif ya estaba");
    if (esp_event_loop_create_default() != ESP_OK) ESP_LOGD(TAG, "bucle de eventos ya estaba");
    if (esp_netif_get_handle_from_ifkey("WIFI_STA_DEF") == NULL) esp_netif_create_default_wifi_sta();

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    const esp_err_t w = esp_wifi_init(&ic);
    if (w != ESP_OK && w != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "no se pudo iniciar WiFi: %s", esp_err_to_name(w));
        return;
    }
    (void)esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_start() != ESP_OK) {
        ESP_LOGE(TAG, "no se pudo arrancar WiFi en STA");
        return;
    }
    (void)esp_wifi_set_ps(WIFI_PS_NONE);

    const esp_err_t c = esp_wifi_set_channel(ESPNOW_CANAL, WIFI_SECOND_CHAN_NONE);
    if (c != ESP_OK)
        ESP_LOGW(TAG, "no pude fijar el canal %d (%s): si el WiFi esta conectado a una red de otro "
                      "canal, ESP-NOW no recibe; desconectar el enlace remoto o poner la camara en ese canal",
                 ESPNOW_CANAL, esp_err_to_name(c));

    if (esp_now_init() != ESP_OK) {
        ESP_LOGE(TAG, "esp_now_init fallo");
        return;
    }
    if (esp_now_register_recv_cb(recv_cb) != ESP_OK) {
        ESP_LOGE(TAG, "no se pudo registrar la recepcion ESP-NOW");
        return;
    }
    ESP_LOGI(TAG, "escuchando la tabla de la camara (canal %d, broadcast) -> hw_camera_feed", ESPNOW_CANAL);
}

void hw_espnow_stats(uint32_t *paquetes, uint32_t *bytes, uint32_t *descartados)
{
    *paquetes = s_paquetes;
    *bytes = s_bytes;
    *descartados = s_descartados;
}
