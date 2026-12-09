#include "wlog.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#define RING_SIZE 8192u
#define WLOG_PORT 4444

static char s_ring[RING_SIZE];
static volatile uint32_t s_head; /* bytes escritos en total */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static int wlog_vprintf(const char *fmt, va_list ap)
{
    char line[256];
    int n = vsnprintf(line, sizeof line, fmt, ap);
    if (n < 0) return n;
    const size_t len = (size_t)n < sizeof line ? (size_t)n : sizeof line - 1;
    portENTER_CRITICAL(&s_mux);
    for (size_t i = 0; i < len; ++i) s_ring[(s_head + i) % RING_SIZE] = line[i];
    s_head += (uint32_t)len;
    portEXIT_CRITICAL(&s_mux);
    return n;
}

size_t wlog_snapshot(char *out, size_t cap)
{
    if (!cap) return 0;
    portENTER_CRITICAL(&s_mux);
    const uint32_t head = s_head;
    size_t len = head < RING_SIZE ? head : RING_SIZE;
    if (len > cap - 1) len = cap - 1;
    for (size_t i = 0; i < len; ++i) out[i] = s_ring[(head - len + i) % RING_SIZE];
    portEXIT_CRITICAL(&s_mux);
    out[len] = 0;
    return len;
}

static void wlog_task(void *arg)
{
    (void)arg;
    int sock = -1;
    uint32_t cur = 0;
    struct sockaddr_in dst = {.sin_family = AF_INET, .sin_port = htons(WLOG_PORT), .sin_addr.s_addr = htonl(INADDR_BROADCAST)};
    char buf[512];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (sock < 0) {
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
            if (sock < 0) continue;
            const int yes = 1;
            setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof yes);
        }
        for (;;) {
            size_t n;
            portENTER_CRITICAL(&s_mux);
            const uint32_t head = s_head;
            if (head - cur > RING_SIZE) cur = head - RING_SIZE; /* se perdio lo mas viejo */
            n = head - cur;
            if (n > sizeof buf) n = sizeof buf;
            for (size_t i = 0; i < n; ++i) buf[i] = s_ring[(cur + i) % RING_SIZE];
            portEXIT_CRITICAL(&s_mux);
            if (!n) break;
            /* sin red (sin IP) sendto falla: se descarta y se sigue, el anillo conserva lo reciente */
            sendto(sock, buf, n, 0, (struct sockaddr *)&dst, sizeof dst);
            cur += (uint32_t)n;
        }
    }
}

void wlog_start(void)
{
    esp_log_set_vprintf(wlog_vprintf);
    xTaskCreate(wlog_task, "wlog", 3072, NULL, 2, NULL);
}
