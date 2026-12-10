/* Firmware "ideal" de la camara del ESP32-S3-CAM: banco + WiFi propio que entrega imagenes.
 *
 * Hace dos cosas a la vez, sin depender de nada mas (ni del cerebro ni de una red externa):
 *
 * 1. BANCO (por el USB nativo): imprime la tabla de vision cada medio segundo (color, centro,
 *    ancho y distancia de cada objeto) y vuelca el cuadro con los comandos de la consola.
 * 2. WiFi PROPIO (SoftAP): levanta su propia red y sirve las imagenes cuando se las piden.
 *       red:      AutoNex-Cam   (WPA2, clave autonexcam)
 *       IP:       192.168.4.1
 *       GET /                 pagina con un boton "mandame una imagen"
 *       GET /camara.jpg       una captura JPEG nueva
 *       GET /camara.bmp       el cuadro sin compresion (RGB565 -> BMP 24 bits), para juzgar color
 *       GET /estado           JSON con la tabla de vision (color, x, ancho, distancia_mm)
 *
 * Ajustes en vivo por la consola USB (una linea de texto, como el firmware del robot):
 *   set <clave> <valor>   cambia un ajuste y lo APLICA AL INSTANTE (la siguiente foto ya lo lleva)
 *   save | defaults | dump | help
 *   Claves: las de vision_config_t, p. ej. camera.exposure, camera.auto_exposure, red.hue_lo, focal_px.
 *   Los registros del sensor (camera.*) solo se aplican con "set camera.apply true".
 *
 * Comandos por la consola USB (una letra):
 *   F  JPEG del cuadro actual en base64      R  RGB565 crudo (160x120) en base64
 *   T  tabla de sensores en hexadecimal      I  informacion del sensor y de los umbrales
 *   W  baja el umbral de saturacion del rojo a 40 (por defecto 50)
 *   E  lo devuelve a 50
 */
#include <stdio.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_now.h"
#include "esp_attr.h"
#include "esp_camera.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"
#include "nvs_flash.h"

#include "camera_source.h"
#include "flip.h"
#include "sensor_table_protocol.h"
#include "vision.h"
#include "vision_config_cmd.h"
#include "vision_settings.h"
#include "vision_table.h"

#define CAM_FLIP_X 0
#define CAM_FLIP_Y 0

#define AP_SSID "AutoNex-Cam"
#define AP_PASS "autonexcam"     /* WPA2: minimo 8 caracteres */
#define AP_CHANNEL 6
#define CAM_W 160                /* QQVGA: lo que fija camera_source.c */
#define CAM_H 120
#define CAM_RAW (CAM_W * CAM_H * 2)

/* ESP-NOW: la tabla va al cerebro por WiFi directo (sin router y sin cable), en el canal del AP. */

static const char *TAG = "camdiag";
static EXT_RAM_BSS_ATTR vision_workspace_t s_ws;

/* Ultimo cuadro y ultima tabla, para que el servidor web los use sin pelear con la vision. */
static uint8_t s_raw[CAM_RAW];
static int s_raw_len;
static wro_sensor_table_t s_tabla;
static SemaphoreHandle_t s_mtx;
static unsigned s_cuadros;

static const char *color_name(unsigned c)
{
    switch (c) {
    case VISION_CLASS_RED: return "rojo";
    case VISION_CLASS_GREEN: return "verde";
    case VISION_CLASS_MAGENTA: return "magenta";
    case VISION_CLASS_ORANGE: return "naranja";
    case VISION_CLASS_BLUE: return "azul";
    default: return "-";
    }
}

/* ------------------------------------------------------------------ consola USB */

static void consola_init(void)
{
    if (usb_serial_jtag_is_driver_installed()) return;
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) ESP_LOGE(TAG, "sin driver USB-Serial-JTAG");
}

static void volcar(const uint8_t *d, size_t n, const char *etiqueta)
{
    static uint8_t out[400];
    printf("---%s %u\n", etiqueta, (unsigned)n);
    for (size_t pos = 0; pos < n; pos += 240) {
        size_t k = 0;
        const size_t trozo = (n - pos > 240) ? 240 : (n - pos);
        if (mbedtls_base64_encode(out, sizeof out, &k, d + pos, trozo) != 0) { printf("---ERROR-B64\n"); return; }
        fwrite(out, 1, k, stdout);
        fputc('\n', stdout);
    }
    printf("---FIN-%s\n", etiqueta);
}

static void informacion(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) { printf("INFO sin sensor\n"); return; }
    printf("INFO PID=0x%02X pixformat=%d resolucion=%d\n", s->id.PID, s->pixformat, s->status.framesize);
    vision_config_t c;
    vision_settings_current(&c);
    printf("INFO geometria: usar_suelo=%d altura_camara=%.1f cm horizonte=%.1f focal=%.1f px ancho_pilar=%.1f cm min_muestras=%d roi=%d..%d\n",
           c.use_ground_distance, c.camera_height_cm, c.horizon_row, c.focal_px, c.pillar_width_cm,
           c.min_samples, c.roi_start, c.roi_end);
    printf("INFO camara: aplicar=%d auto_exp=%d exp=%d auto_gan=%d gan=%d auto_wb=%d wb=%d brillo=%d contraste=%d sat=%d\n",
           c.camera.apply, c.camera.auto_exposure, c.camera.exposure, c.camera.auto_gain, c.camera.gain,
           c.camera.auto_wb, c.camera.wb_mode, c.camera.brightness, c.camera.contrast, c.camera.saturation);
    for (int i = 1; i < VISION_CLASS_COUNT; ++i) {
        printf("INFO color %d (%s): tono %d..%d sat_min %u val_min %u activo=%d\n", i, color_name(i),
               c.hsv[i].hue_lo, c.hsv[i].hue_hi, c.hsv[i].sat_min, c.hsv[i].val_min, c.hsv[i].enabled);
    }
}

/* Ajustes en vivo: lineas "set/save/dump/defaults". Un cambio llega a la camara en el mismo instante: los registros del
 * sensor se escriben ya y la vision usa los umbrales nuevos desde el cuadro siguiente, asi que /camara.jpg ya los lleva. */
static void ajustes_evento(vision_cmd_parser_t *p, vision_cmd_event_t ev, vision_config_t *working, vision_config_t *config,
                           unsigned *cuadros_desde_ajuste)
{
    switch (ev) {
    case VISION_CMD_CHANGED:
        vision_settings_submit(working, false);
        vision_settings_current(config);                 /* ya saneada */
        *working = *config;
        vision_camera_apply_settings(&config->camera);
        *cuadros_desde_ajuste = 0;
        printf("INFO cfg: aplicado (sin guardar: escribe 'save')\n");
        break;
    case VISION_CMD_SAVE:
        printf("INFO cfg: guardar -> %s\n", esp_err_to_name(vision_settings_save()));
        break;
    case VISION_CMD_DEFAULTS:
        vision_settings_reset();
        vision_settings_current(config);
        *working = *config;
        config->use_ground_distance = false;
        working->use_ground_distance = false;
        vision_camera_apply_settings(&config->camera);
        *cuadros_desde_ajuste = 0;
        printf("INFO cfg: valores de fabrica\n");
        break;
    case VISION_CMD_DUMP: {
        static char texto[3072];
        vision_config_format(config, texto, sizeof texto);
        printf("%s", texto);
        printf("# fin\n");
        break;
    }
    case VISION_CMD_REPLY: printf("INFO cfg: %s\n", p->reply); break;
    case VISION_CMD_ERROR: printf("INFO cfg: error: %s\n", p->reply); break;
    default: break;
    }
}

/* ------------------------------------------------------------------ servidor web */

static esp_err_t h_raiz(httpd_req_t *r)
{
    static const char pagina[] =
        "<!doctype html><meta charset=utf-8><title>AutoNex camara</title>"
        "<style>body{font-family:system-ui;margin:24px;background:#111;color:#eee}"
        "img{max-width:100%;image-rendering:pixelated;border:1px solid #333;margin-top:12px}"
        "button{font-size:1.1rem;padding:10px 18px;border-radius:8px;border:0;background:#2b8;color:#041;cursor:pointer}"
        "code{color:#9cf}</style>"
        "<h2>AutoNex - camara</h2>"
        "<p>Red <code>AutoNex-Cam</code> &middot; <code>http://192.168.4.1/camara.jpg</code></p>"
        "<button onclick=\"document.getElementById('f').src='/camara.jpg?t='+Date.now()\">Mandame una imagen</button>"
        "<br><img id=f alt='aqui aparece la foto'>"
        "<p><a style=color:#9cf href='/camara.bmp'>camara.bmp</a> (sin compresion, color exacto) &middot; "
        "<a style=color:#9cf href='/estado'>estado</a></p>";
    httpd_resp_set_type(r, "text/html; charset=utf-8");
    return httpd_resp_send(r, pagina, sizeof pagina - 1);
}

/* Copia el ultimo cuadro para trabajarlo fuera del candado. Devuelve bytes o 0. */
static int copiar_cuadro(uint8_t *dst, size_t cap)
{
    int n = 0;
    if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(200)) != pdTRUE) return 0;
    if (s_raw_len > 0 && (size_t)s_raw_len <= cap) {
        memcpy(dst, s_raw, (size_t)s_raw_len);
        n = s_raw_len;
    }
    xSemaphoreGive(s_mtx);
    return n;
}

static esp_err_t h_estado(httpd_req_t *r)
{
    wro_sensor_table_t t;
    unsigned cuadros = 0;
    if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(200)) == pdTRUE) {
        t = s_tabla;
        cuadros = s_cuadros;
        xSemaphoreGive(s_mtx);
    } else {
        memset(&t, 0, sizeof t);
    }
    char buf[512];
    int n = snprintf(buf, sizeof buf,
                     "{\"cuadros\":%u,\"valid\":%d,\"accion\":%d,\"objetos\":%u,\"aviso\":\"camara del S3 (AutoNex-Cam)\",\"objs\":[",
                     cuadros, t.valid, t.action, t.object_count);
    for (unsigned i = 0; i < t.object_count && n > 0 && n < (int)sizeof buf - 80; ++i) {
        const wro_table_object_t *o = &t.objects[i];
        n += snprintf(buf + n, sizeof buf - (size_t)n,
                      "%s{\"color\":%u,\"nombre\":\"%s\",\"x\":%u,\"ancho\":%u,\"dist_mm\":%u,\"flags\":%u}",
                      i ? "," : "", o->color, color_name(o->color), o->center_x_px, o->width_px,
                      o->distance_mm, o->flags);
    }
    if (n > 0) snprintf(buf + n, sizeof buf - (size_t)n, "]}");
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, buf);
}

static esp_err_t h_jpg(httpd_req_t *r)
{
    uint8_t *raw = malloc(CAM_RAW);
    if (!raw) return httpd_resp_send_500(r);
    const int n = copiar_cuadro(raw, CAM_RAW);
    if (n < CAM_W * CAM_H * 2) { free(raw); return httpd_resp_send_err(r, HTTPD_404_NOT_FOUND, "sin cuadro"); }
    camera_fb_t fb = {.buf = raw, .len = (size_t)n, .width = CAM_W, .height = CAM_H,
                      .format = PIXFORMAT_RGB565, .timestamp = {0}};
    uint8_t *jpg = NULL;
    size_t len = 0;
    esp_err_t e;
    if (frame2jpg(&fb, 85, &jpg, &len) && len) {
        httpd_resp_set_type(r, "image/jpeg");
        httpd_resp_set_hdr(r, "Cache-Control", "no-store");
        e = httpd_resp_send(r, (const char *)jpg, (ssize_t)len);
        free(jpg);
    } else {
        e = httpd_resp_send_500(r);
    }
    free(raw);
    return e;
}

static esp_err_t h_bmp(httpd_req_t *r)
{
    uint8_t *raw = malloc(CAM_RAW);
    if (!raw) return httpd_resp_send_500(r);
    const int n = copiar_cuadro(raw, CAM_RAW);
    if (n < CAM_W * CAM_H * 2) { free(raw); return httpd_resp_send_err(r, HTTPD_404_NOT_FOUND, "sin cuadro"); }
    const int row = (CAM_W * 3 + 3) & ~3, size = 54 + row * CAM_H;
    uint8_t *bmp = calloc(1, (size_t)size);
    if (!bmp) { free(raw); return httpd_resp_send_500(r); }
    bmp[0] = 'B'; bmp[1] = 'M';
    bmp[2] = (uint8_t)size; bmp[3] = (uint8_t)(size >> 8); bmp[4] = (uint8_t)(size >> 16); bmp[5] = (uint8_t)(size >> 24);
    bmp[10] = 54; bmp[14] = 40;
    bmp[18] = CAM_W; bmp[19] = 0; bmp[22] = CAM_H; bmp[23] = 0;
    bmp[26] = 1; bmp[28] = 24;
    for (int y = 0; y < CAM_H; ++y) {
        uint8_t *dst = bmp + 54 + (CAM_H - 1 - y) * row;
        for (int x = 0; x < CAM_W; ++x) {
            const uint16_t p = (uint16_t)((raw[(y * CAM_W + x) * 2] << 8) | raw[(y * CAM_W + x) * 2 + 1]);
            dst[x * 3 + 0] = (uint8_t)(((p & 0x1F) * 255) / 31);
            dst[x * 3 + 1] = (uint8_t)((((p >> 5) & 0x3F) * 255) / 63);
            dst[x * 3 + 2] = (uint8_t)((((p >> 11) & 0x1F) * 255) / 31);
        }
    }
    httpd_resp_set_type(r, "image/bmp");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    const esp_err_t e = httpd_resp_send(r, (const char *)bmp, size);
    free(bmp);
    free(raw);
    return e;
}

static void web_init(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 8;
    cfg.lru_purge_enable = true;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) { printf("web: no se pudo iniciar el servidor\n"); return; }
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_raiz},
        {.uri = "/camara.jpg", .method = HTTP_GET, .handler = h_jpg},
        {.uri = "/camara.bmp", .method = HTTP_GET, .handler = h_bmp},
        {.uri = "/estado", .method = HTTP_GET, .handler = h_estado},
    };
    for (size_t i = 0; i < sizeof uris / sizeof uris[0]; ++i) {
        if (httpd_register_uri_handler(srv, &uris[i]) != ESP_OK) printf("web: no se pudo registrar %s\n", uris[i].uri);
    }
    printf("web: listo en http://192.168.4.1/  (/camara.jpg, /camara.bmp, /estado)\n");
}

static void wifi_ap_init(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    if (e != ESP_OK) { printf("wifi: NVS fallo: %s\n", esp_err_to_name(e)); return; }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&ic) != ESP_OK) { printf("wifi: no se pudo iniciar el driver\n"); return; }
    wifi_config_t wc = {0};
    strncpy((char *)wc.ap.ssid, AP_SSID, sizeof wc.ap.ssid);
    strncpy((char *)wc.ap.password, AP_PASS, sizeof wc.ap.password);
    wc.ap.ssid_len = (uint8_t)strlen(AP_SSID);
    wc.ap.channel = AP_CHANNEL;
    wc.ap.max_connection = 4;
    wc.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    if (esp_wifi_start() != ESP_OK) { printf("wifi: no arranco el AP\n"); return; }
    printf("wifi: red propia \"%s\" clave \"%s\" (WPA2), IP 192.168.4.1\n", AP_SSID, AP_PASS);
}

/* ------------------------------------------------------------------ ESP-NOW al cerebro
 *
 * La tabla de sensores va al ESP32 del cerebro por ESP-NOW (WiFi directo, sin router y sin
 * cable). Se manda a broadcast para no depender de la MAC del otro lado: asi el cerebro solo
 * tiene que escuchar. Los dos tienen que estar en el mismo canal (6, el del SoftAP).
 * El receptor del cerebro va aparte; este firmware solo emite. */

static uint8_t s_espnow_peer[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   /* broadcast */
static bool s_espnow_on;
static volatile unsigned s_envios, s_envios_ok, s_envios_mal;

static void envio_cb(const esp_now_send_info_t *info, esp_now_send_status_t st)
{
    (void)info;
    if (st == ESP_NOW_SEND_SUCCESS) ++s_envios_ok;
    else ++s_envios_mal;
}

static void espnow_init(void)
{
    if (esp_now_init() != ESP_OK) {
        printf("espnow: no se pudo iniciar\n");
        return;
    }
    esp_now_register_send_cb(envio_cb);
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, s_espnow_peer, 6);
    p.channel = AP_CHANNEL;
    p.ifidx = WIFI_IF_AP;         /* la placa vive en modo AP; el WiFi ya esta arrancado */
    p.encrypt = false;
    if (esp_now_add_peer(&p) != ESP_OK) {
        printf("espnow: no se pudo agregar el destino broadcast\n");
        return;
    }
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_AP, mac);
    s_espnow_on = true;
    printf("espnow: listo, MAC AP %02X:%02X:%02X:%02X:%02X:%02X, destino broadcast, canal %d\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], AP_CHANNEL);
}

static void espnow_tabla(const wro_sensor_table_t *t)
{
    if (!s_espnow_on) return;
    uint8_t pkt[WRO_TABLE_MAX_SIZE];
    const size_t len = wro_sensor_table_encode(t, pkt, sizeof pkt);
    if (!len) return;
    ++s_envios;
    esp_now_send(s_espnow_peer, pkt, len);
}

/* ------------------------------------------------------------------ principal */

void app_main(void)
{
    consola_init();
    printf("\n== AutoNex camara: diagnostico por USB + WiFi propio con imagenes ==\n");
    printf("comandos USB: F=jpeg  R=rgb565  T=tabla  I=info  W/E=umbral rojo | texto: set <clave> <valor>, save, defaults, dump\n");

    s_mtx = xSemaphoreCreateMutex();

    vision_config_t config;
    /* Sin esto la configuracion llega a cero (ventanas desactivadas) y no detecta nada. */
    esp_err_t err_settings = vision_settings_init();
    printf("ajustes de vision: %s\n", esp_err_to_name(err_settings));
    vision_settings_current(&config);
    /* Este firmware es de color y presencia: el modelo del suelo solo estorba si la camara no
     * esta montada en el coche y puede descartar objetos por "estar sobre el horizonte". */
    printf("INFO config: usar_suelo=%d horizonte=%.1f altura=%.1f focal=%.1f\n", config.use_ground_distance,
           config.horizon_row, config.camera_height_cm, config.focal_px);
    config.use_ground_distance = false;

    const esp_err_t err = vision_camera_init();
    printf("camara: %s\n", esp_err_to_name(err));
    if (err != ESP_OK) {
        printf("SIN CAMARA: revisa el conector y la alimentacion\n");
        for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vision_camera_apply_settings(&config.camera);
    informacion();

    wifi_ap_init();
    web_init();
    espnow_init();

    uint16_t seq = 0;
    int64_t t_ult = 0;
    static vision_cmd_parser_t parser;
    vision_cmd_reset(&parser);
    vision_config_t working = config;
    char linea[VISION_CONFIG_WIRE_MAX];
    size_t linea_n = 0;
    int64_t linea_t = 0;
    unsigned cuadros_desde_ajuste = 0;
    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        if (fb->format != PIXFORMAT_RGB565) {
            printf("formato inesperado %d\n", fb->format);
            esp_camera_fb_return(fb);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        flip_rgb565(fb->buf, fb->width, fb->height, CAM_FLIP_X, CAM_FLIP_Y);
        vision_result_t r = {.action = V_STOP};
        vision_process_cfg(fb->buf, fb->len, fb->width, fb->height, false, &config, &s_ws, &r);
        wro_sensor_table_t table;
        vision_table_build(&r, fb->width, seq++, (uint32_t)(esp_timer_get_time() / 1000), &table);
        /* Al cerebro, por UART0 (igual que code/S3 Robot): es lo que hace aparecer cam_ok=1
         * y cam_bytes subiendo en la telemetria $T del robot. */
        espnow_tabla(&table);

        if (fb->len <= CAM_RAW) {
            if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                memcpy(s_raw, fb->buf, fb->len);
                s_raw_len = (int)fb->len;
                s_tabla = table;
                ++s_cuadros;
                xSemaphoreGive(s_mtx);
            }
        }

        const int64_t ahora = esp_timer_get_time();
        if (ahora - t_ult >= 500000) {
            t_ult = ahora;
            printf("TABLA cuadros=%u valid=%d accion=%d objetos=%u linea_naranja=%u linea_azul=%u\n",
                   s_cuadros, table.valid, table.action, table.object_count, table.line_orange_row, table.line_blue_row);
            if (s_espnow_on) printf("espnow: enviados=%u ok=%u fallos=%u\n", s_envios, s_envios_ok, s_envios_mal);
            for (unsigned i = 0; i < table.object_count; ++i) {
                const wro_table_object_t *o = &table.objects[i];
                printf("OBJ %u color=%u(%s) x=%u ancho=%u dist=%u mm flags=0x%02X\n", i, o->color,
                       color_name(o->color), o->center_x_px, o->width_px, o->distance_mm, o->flags);
            }
        }

        /* Consola: una letra suelta = orden del banco (F, R, T, I, W, E); una linea con texto = ajuste en vivo.
         * La letra se da por suelta si no llega nada mas en 40 ms o si viene seguida de Enter. */
        uint8_t cmd[64];
        const int n = usb_serial_jtag_read_bytes(cmd, sizeof cmd, 0);
        char letra = 0;
        for (int i = 0; i < n; ++i) {
            const char c = (char)cmd[i];
            if (c == '\n' || c == '\r') {
                if (linea_n == 1) letra = linea[0];
                else if (linea_n > 1) {
                    for (size_t k = 0; k < linea_n; ++k) {
                        const vision_cmd_event_t ev = vision_cmd_feed(&parser, (uint8_t)linea[k], &working);
                        if (ev != VISION_CMD_NONE) ajustes_evento(&parser, ev, &working, &config, &cuadros_desde_ajuste);
                    }
                    const vision_cmd_event_t ev = vision_cmd_feed(&parser, '\n', &working);
                    if (ev != VISION_CMD_NONE) ajustes_evento(&parser, ev, &working, &config, &cuadros_desde_ajuste);
                }
                linea_n = 0;
            } else if (linea_n < sizeof linea) {
                linea[linea_n++] = c;
                linea_t = esp_timer_get_time();
            }
        }
        if (!letra && linea_n == 1 && esp_timer_get_time() - linea_t > 40000) { letra = linea[0]; linea_n = 0; }
        if (letra) {
            const char c = letra;
            if (c == 'F' || c == 'f') {
                uint8_t *jpg = NULL;
                size_t len = 0;
                if (frame2jpg(fb, 85, &jpg, &len) && len) { volcar(jpg, len, "JPEG"); free(jpg); }
                else printf("---ERROR-JPEG\n");
            } else if (c == 'R' || c == 'r') {
                volcar(fb->buf, fb->len, "RGB565");
            } else if (c == 'T' || c == 't') {
                uint8_t pkt[WRO_TABLE_MAX_SIZE];
                const size_t len = wro_sensor_table_encode(&table, pkt, sizeof pkt);
                printf("---TABLA %u\n", (unsigned)len);
                for (size_t k = 0; k < len; ++k) printf("%02X", pkt[k]);
                printf("\n---FIN-TABLA\n");
            } else if (c == 'I' || c == 'i') {
                informacion();
            } else if (c == 'W' || c == 'w') {
                config.hsv[VISION_CLASS_RED].sat_min = 40;
                working = config;
                printf("INFO rojo: sat_min=40 (por defecto 50)\n");
            } else if (c == 'E' || c == 'e') {
                config.hsv[VISION_CLASS_RED].sat_min = 50;
                working = config;
                printf("INFO rojo: sat_min=50 (por defecto)\n");
            }
        }
        /* "Congelar tras N cuadros": deja converger exposicion/ganancia/blancos y los fija. */
        if (config.camera.apply && config.camera.lock_after_frames > 0 && ++cuadros_desde_ajuste == config.camera.lock_after_frames)
            vision_camera_lock_auto();
        esp_camera_fb_return(fb);
    }
}
