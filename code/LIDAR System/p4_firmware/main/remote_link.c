#include "remote_link.h"

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_core_dump.h"
#include "esp_crt_bundle.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/md.h"
#include "mbedtls/sha256.h"
#include "sdkconfig.h"

static const char *TAG = "remoto";

#ifndef WRO_REMOTE_KEY
#define WRO_REMOTE_KEY ""        /* la pone CMakeLists.txt desde clave_remota.txt */
#endif

#define RING_SIZE        (48 * 1024)
#define CHUNK_SIZE       (8 * 1024)
#define SEND_PERIOD_MS   400
#define VERIFY_LIMIT_US  (180LL * 1000000)

static char *s_ring;
static size_t s_head, s_len;
static uint32_t s_dropped;
static SemaphoreHandle_t s_lock;
static vprintf_like_t s_prev_vprintf;
static volatile bool s_got_ip, s_ota_busy;
static char s_url[160];
static char s_auth[96];

/* ---- Cola de logs ----------------------------------------------------------- */

void remote_link_write(const char *s, size_t n)
{
    if (!s_ring || n > RING_SIZE) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) != pdTRUE) return;
    if (s_len + n > RING_SIZE) {                       /* llena: se pierde lo mas viejo */
        const size_t drop = s_len + n - RING_SIZE;
        s_head = (s_head + drop) % RING_SIZE;
        s_len -= drop;
        s_dropped += drop;
    }
    for (size_t i = 0; i < n; ++i) s_ring[(s_head + s_len + i) % RING_SIZE] = s[i];
    s_len += n;
    xSemaphoreGive(s_lock);
}

static size_t ring_take(char *out, size_t max)
{
    size_t n = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_dropped) {
        n = (size_t)snprintf(out, max, "[remoto] %lu bytes de log perdidos (red lenta)\n", (unsigned long)s_dropped);
        s_dropped = 0;
    }
    while (s_len && n < max) {
        out[n++] = s_ring[s_head];
        s_head = (s_head + 1) % RING_SIZE;
        --s_len;
    }
    xSemaphoreGive(s_lock);
    return n;
}

static int tee_vprintf(const char *fmt, va_list ap)
{
    char line[256];
    va_list copy;
    va_copy(copy, ap);
    const int n = vsnprintf(line, sizeof(line), fmt, copy);
    va_end(copy);
    if (n > 0) remote_link_write(line, n < (int)sizeof(line) ? (size_t)n : sizeof(line) - 1);
    return s_prev_vprintf(fmt, ap);
}

bool remote_link_ota_busy(void) { return s_ota_busy; }

/* ---- Wi-Fi (la radio esta en el C6; la API es la de siempre) ----------------- */

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *e = data;
        if (s_got_ip) ESP_LOGW(TAG, "Wi-Fi caido (motivo %d)", e->reason);
        s_got_ip = false;
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "Wi-Fi conectado, IP " IPSTR, IP2STR(&e->ip_info.ip));
        s_got_ip = true;
    }
}

static bool wifi_start(void)
{
    esp_err_t err = esp_netif_init();
    if (err == ESP_OK) err = esp_event_loop_create_default();
    if (err == ESP_ERR_INVALID_STATE) err = ESP_OK;
    if (err != ESP_OK || !esp_netif_create_default_wifi_sta()) return false;

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "el ESP32-C6 no responde: %s", esp_err_to_name(err));
        return false;
    }
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, NULL);

    wifi_config_t cfg = {0};
    strlcpy((char *)cfg.sta.ssid, CONFIG_WRO_REMOTE_SSID, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, CONFIG_WRO_REMOTE_PASS, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = CONFIG_WRO_REMOTE_PASS[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
        return false;
    esp_wifi_set_ps(WIFI_PS_NONE);
    ESP_LOGI(TAG, "buscando la red \"%s\"", CONFIG_WRO_REMOTE_SSID);
    return true;
}

/* Las redes de hotel suelen pedir aceptar condiciones en un navegador antes de dar internet. */
static void check_captive_portal(void)
{
    const esp_http_client_config_t cfg = {
        .url = "http://connectivitycheck.gstatic.com/generate_204",
        .timeout_ms = 8000,
        .disable_auto_redirect = true,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return;
    const esp_err_t err = esp_http_client_perform(c);
    const int status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    if (err == ESP_OK && status != 204) {
        uint8_t mac[6] = {0};
        esp_wifi_get_mac(WIFI_IF_STA, mac);
        ESP_LOGE(TAG, "PORTAL CAUTIVO (HTTP %d): la red pide iniciar sesion. Pide en recepcion que autoricen la MAC "
                 MACSTR " o usa el hotspot de un telefono", status, MAC2STR(mac));
    }
}

/* ---- Direccion del PC ------------------------------------------------------- */

static void to_hex(const uint8_t *in, size_t n, char *out)
{
    for (size_t i = 0; i < n; ++i) sprintf(out + 2 * i, "%02x", in[i]);
}

/* GET corto a memoria. Devuelve los bytes leidos o -1. */
static int http_get(const char *url, char *out, size_t max)
{
    const esp_http_client_config_t cfg = { .url = url, .timeout_ms = 10000, .crt_bundle_attach = esp_crt_bundle_attach };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return -1;
    int got = -1;
    if (esp_http_client_open(c, 0) == ESP_OK) {
        esp_http_client_fetch_headers(c);
        if (esp_http_client_get_status_code(c) == 200) got = esp_http_client_read_response(c, out, (int)max - 1);
    }
    if (got >= 0) out[got] = 0;
    esp_http_client_cleanup(c);
    return got;
}

/* El tunel gratuito cambia de direccion en cada arranque: el PC la publica en ntfy.sh firmada con
 * la clave ("<url> <hmac>"), en un tema que solo se deduce de la clave. Sin firma valida se ignora. */
static bool discover_url(void)
{
    if (CONFIG_WRO_REMOTE_URL[0]) {
        strlcpy(s_url, CONFIG_WRO_REMOTE_URL, sizeof(s_url));
        return true;
    }
    uint8_t h[32];
    char hex[65], topic_url[128];
    mbedtls_sha256((const unsigned char *)WRO_REMOTE_KEY, strlen(WRO_REMOTE_KEY), h, 0);
    to_hex(h, 12, hex);
    snprintf(topic_url, sizeof(topic_url), "https://ntfy.sh/autonex-%s/raw?poll=1&since=1h", hex);

    static char body[4096];
    if (http_get(topic_url, body, sizeof(body)) <= 0) return false;
    bool found = false;
    char *save = NULL;
    for (char *line = strtok_r(body, "\r\n", &save); line; line = strtok_r(NULL, "\r\n", &save)) {
        char *sig = strchr(line, ' ');
        if (!sig || strncmp(line, "https://", 8)) continue;
        *sig++ = 0;
        mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                        (const unsigned char *)WRO_REMOTE_KEY, strlen(WRO_REMOTE_KEY),
                        (const unsigned char *)line, strlen(line), h);
        to_hex(h, 32, hex);
        if (!strcmp(hex, sig) && strlen(line) < sizeof(s_url)) {
            strcpy(s_url, line);                       /* la ultima valida es la vigente */
            found = true;
        }
    }
    return found;
}

/* ---- Envio de logs y ordenes ------------------------------------------------ */

static esp_http_client_handle_t new_client(const char *path, int timeout_ms)
{
    char url[200];
    snprintf(url, sizeof(url), "%s%s", s_url, path);
    const esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = timeout_ms,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .keep_alive_enable = true,
        .buffer_size = 4096,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (c) esp_http_client_set_header(c, "Authorization", s_auth);
    return c;
}

/* POST de un trozo de log; la respuesta trae la orden pendiente (o nada). */
static bool post_log(esp_http_client_handle_t c, const char *data, size_t n, char *reply, size_t reply_max)
{
    esp_http_client_set_method(c, HTTP_METHOD_POST);
    if (esp_http_client_open(c, (int)n) != ESP_OK) goto fail;
    if (n && esp_http_client_write(c, data, (int)n) != (int)n) goto fail;
    if (esp_http_client_fetch_headers(c) < 0 || esp_http_client_get_status_code(c) != 200) goto fail;
    const int got = esp_http_client_read_response(c, reply, (int)reply_max - 1);
    if (got < 0) goto fail;
    reply[got] = 0;
    return true;
fail:
    esp_http_client_close(c);
    return false;
}

static bool ota_download(size_t size, const char *sha_hex)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part || !size || size > part->size) {
        ESP_LOGE(TAG, "OTA: tamano %u no valido", (unsigned)size);
        return false;
    }
    esp_http_client_handle_t c = new_client("/dev/fw", 20000);
    if (!c) return false;
    static uint8_t buf[4096];
    esp_ota_handle_t ota = 0;
    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts(&sha, 0);
    size_t total = 0;
    bool ok = esp_http_client_open(c, 0) == ESP_OK && esp_http_client_fetch_headers(c) >= 0 &&
              esp_http_client_get_status_code(c) == 200 && esp_ota_begin(part, size, &ota) == ESP_OK;
    while (ok && total < size) {
        const int got = esp_http_client_read(c, (char *)buf, sizeof(buf));
        if (got <= 0 || total + got > size) { ok = false; break; }
        mbedtls_sha256_update(&sha, buf, got);
        ok = esp_ota_write(ota, buf, got) == ESP_OK;
        total += got;
    }
    uint8_t h[32];
    char hex[65];
    mbedtls_sha256_finish(&sha, h);
    mbedtls_sha256_free(&sha);
    to_hex(h, 32, hex);
    esp_http_client_cleanup(c);
    if (ok && total == size && !strcmp(hex, sha_hex)) {
        if (esp_ota_end(ota) == ESP_OK && esp_ota_set_boot_partition(part) == ESP_OK) return true;
    } else if (ota) {
        esp_ota_abort(ota);
    }
    ESP_LOGE(TAG, "OTA fallida (%u de %u bytes)", (unsigned)total, (unsigned)size);
    return false;
}

static void report_last_crash(void)
{
    ESP_LOGW(TAG, "arranque: reset_reason=%d, particion %s", (int)esp_reset_reason(),
             esp_ota_get_running_partition()->label);
    /* El resumen del volcado solo existe si el coredump a flash esta compilado, y sus campos extra
     * son de la arquitectura (P4/RISC-V: ra/mcause/mtval; ESP32-S3/Xtensa: exc_cause/exc_vaddr).
     * Sin esta guarda no compila en un target con coredump apagado. */
#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH && CONFIG_ESP_COREDUMP_DATA_FORMAT_ELF
    if (esp_core_dump_image_check() != ESP_OK) return;
    esp_core_dump_summary_t *s = malloc(sizeof(*s));
    if (s && esp_core_dump_get_summary(s) == ESP_OK) {
#if CONFIG_IDF_TARGET_ARCH_XTENSA
        ESP_LOGE(TAG, "CUELGUE anterior: tarea=%s pc=0x%08lx causa=0x%lx vaddr=0x%08lx",
                 s->exc_task, (unsigned long)s->exc_pc, (unsigned long)s->ex_info.exc_cause,
                 (unsigned long)s->ex_info.exc_vaddr);
#else
        ESP_LOGE(TAG, "CUELGUE anterior: tarea=%s pc=0x%08lx ra=0x%08lx mcause=0x%lx mtval=0x%08lx",
                 s->exc_task, (unsigned long)s->exc_pc, (unsigned long)s->ex_info.ra,
                 (unsigned long)s->ex_info.mcause, (unsigned long)s->ex_info.mtval);
#endif
        esp_core_dump_image_erase();
    }
    free(s);
#endif
}

static void remote_task(void *arg)
{
    (void)arg;
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    bool pending = esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY;
    if (!wifi_start()) ESP_LOGE(TAG, "enlace remoto sin Wi-Fi");

    static char chunk[CHUNK_SIZE];
    char reply[128];
    size_t n = 0;
    int ok_posts = 0, failures = 0;
    bool portal_checked = false;
    esp_http_client_handle_t client = NULL;
    TickType_t last_send = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SEND_PERIOD_MS));

        /* Un firmware cargado a distancia que no logra volver a conectar se deshace solo. */
        if (pending && esp_timer_get_time() > VERIFY_LIMIT_US) {
            ESP_LOGE(TAG, "el firmware nuevo no conecto: se vuelve al anterior");
            esp_ota_mark_app_invalid_rollback_and_reboot();
            pending = false;
        }
        if (!s_got_ip) continue;

        if (!client) {
            if (!portal_checked) { check_captive_portal(); portal_checked = true; }
            if (!discover_url()) {
                ESP_LOGW(TAG, "el PC no esta publicando su direccion: arranca remoto/servidor.py");
                vTaskDelay(pdMS_TO_TICKS(10000));
                continue;
            }
            ESP_LOGI(TAG, "enviando logs a %s", s_url);
            client = new_client("/dev/log", 10000);
            if (!client) continue;
        }

        if (!n) n = ring_take(chunk, sizeof(chunk));
        if (!n && xTaskGetTickCount() - last_send < pdMS_TO_TICKS(2000)) continue;

        if (!post_log(client, chunk, n, reply, sizeof(reply))) {
            if (++failures >= 5) {                     /* el tunel puede haber cambiado */
                esp_http_client_cleanup(client);
                client = NULL;
                failures = 0;
                portal_checked = false;
            }
            continue;                                  /* el trozo se reintenta */
        }
        last_send = xTaskGetTickCount();
        n = 0;
        failures = 0;
        if (pending && ++ok_posts >= 5) {
            esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGI(TAG, "firmware nuevo confirmado");
            pending = false;
        }

        unsigned size = 0;
        char sha[65] = {0};
        if (sscanf(reply, "OTA %u %64s", &size, sha) == 2) {
            s_ota_busy = true;
            ESP_LOGW(TAG, "descargando firmware nuevo (%u bytes), robot parado", size);
            vTaskDelay(pdMS_TO_TICKS(300));
            const bool ok = ota_download(size, sha);
            ESP_LOGW(TAG, "%s", ok ? "OTA grabada: reiniciando" : "OTA cancelada: sigue el firmware actual");
            const size_t m = ring_take(chunk, sizeof(chunk));
            post_log(client, chunk, m, reply, sizeof(reply));
            if (ok) esp_restart();
            s_ota_busy = false;
        } else if (!strncmp(reply, "REBOOT", 6)) {
            s_ota_busy = true;
            ESP_LOGW(TAG, "reinicio pedido desde el PC");
            const size_t m = ring_take(chunk, sizeof(chunk));
            post_log(client, chunk, m, reply, sizeof(reply));
            vTaskDelay(pdMS_TO_TICKS(300));
            esp_restart();
        }
    }
}

void remote_link_start(void)
{
    if (!WRO_REMOTE_KEY[0]) {
        ESP_LOGW(TAG, "sin clave_remota.txt al compilar: enlace remoto desactivado");
        return;
    }
    s_lock = xSemaphoreCreateMutex();
    s_ring = malloc(RING_SIZE);
    if (!s_lock || !s_ring) return;
    snprintf(s_auth, sizeof(s_auth), "Bearer %s", WRO_REMOTE_KEY);
    s_prev_vprintf = esp_log_set_vprintf(tee_vprintf);
    report_last_crash();
    xTaskCreate(remote_task, "remoto", 8192, NULL, 3, NULL);
}
