#include "scs_protocol.h"
#include <math.h>

size_t scs_packet(uint8_t *out, size_t cap, uint8_t id, uint8_t instruction,
                  const uint8_t *params, size_t n)
{
    if (!out || id > 253 || n > 253 || cap < n + 6 || (n && !params)) return 0;
    out[0] = out[1] = 0xff; out[2] = id; out[3] = (uint8_t)(n + 2); out[4] = instruction;
    unsigned sum = out[2] + out[3] + out[4];
    for (size_t i = 0; i < n; ++i) { out[5 + i] = params[i]; sum += params[i]; }
    out[5 + n] = (uint8_t)~sum;
    return n + 6;
}

bool scs_status_byte(scs_parser_t *p, uint8_t b, uint8_t id)
{
    if (!p) return false;
    if (p->count == 0 && b != 0xff) return false;
    if (p->count == 1 && b != 0xff) { p->count = 0; return false; }
    p->frame[p->count++] = b;
    if (p->count == 4) {
        if (p->frame[3] < 2) { p->count = 0; return false; }
        p->expected = (size_t)p->frame[3] + 4;
    }
    if (p->expected && p->count == p->expected) {
        unsigned sum = 0;
        for (size_t i = 2; i < p->count; ++i) sum += p->frame[i];
        const bool ok = p->frame[2] == id && p->frame[3] == 2 &&
                        (sum & 0xff) == 0xff && p->frame[4] == 0;
        p->count = p->expected = 0;
        return ok;
    }
    return false;
}

bool scs_steering_position(float degrees, float left_deg, float right_deg,
                           int left, int center, int right, uint16_t *position)
{
    if (!position || !isfinite(degrees) || !isfinite(left_deg) || !isfinite(right_deg) ||
        left_deg <= 0 || right_deg <= 0 || left < 0 || left > 1023 || center < 0 || center > 1023 ||
        right < 0 || right > 1023 || !((left < center && center < right) || (right < center && center < left))) return false;
    const float limit = degrees >= 0 ? right_deg : left_deg;
    float ratio = fabsf(degrees) / limit;
    if (ratio > 1) ratio = 1;
    const int end = degrees >= 0 ? right : left;
    *position = (uint16_t)lroundf(center + ratio * (end - center));
    return true;
}
