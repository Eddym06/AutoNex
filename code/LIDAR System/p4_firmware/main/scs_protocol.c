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

/* Coloca la posicion a una fraccion 0..1 del recorrido hacia un extremo, descontando la zona
 * muerta: las unidades que el servo gira antes de que la rueda empiece a moverse (desfase
 * medido en el banco de direccion). */
static bool side_position(float ratio, int center, int end, int deadband, uint16_t *position)
{
    if (deadband < 0 || end == center) return false;
    const int dir = end > center ? 1 : -1;
    const int start = center + dir * deadband;
    const int span = end - start;
    if (span * dir <= 0) return false;   /* la zona muerta se come todo el recorrido */
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    *position = (uint16_t)lroundf((float)start + ratio * (float)span);
    return true;
}

bool scs_steering_position(float degrees, float left_deg, float right_deg,
                           int left, int center, int right,
                           int left_deadband, int right_deadband, uint16_t *position)
{
    if (!position || !isfinite(degrees) || !isfinite(left_deg) || !isfinite(right_deg) ||
        left_deg <= 0 || right_deg <= 0 || left < 0 || left > 1023 || center < 0 || center > 1023 ||
        right < 0 || right > 1023 || left_deadband < 0 || right_deadband < 0 ||
        !((left < center && center < right) || (right < center && center < left))) return false;
    if (fabsf(degrees) < 1e-4f) {   /* recto: al centro, la rueda queda recta en toda la zona muerta */
        *position = (uint16_t)center;
        return true;
    }
    const bool to_right = degrees > 0.0f;
    const float limit = to_right ? right_deg : left_deg;
    float ratio = fabsf(degrees) / limit;
    if (ratio > 1.0f) ratio = 1.0f;
    return to_right ? side_position(ratio, center, right, right_deadband, position)
                    : side_position(ratio, center, left, left_deadband, position);
}
