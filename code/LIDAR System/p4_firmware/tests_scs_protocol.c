#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main/scs_protocol.h"

static bool feed(scs_parser_t *p, const uint8_t *buf, size_t n, uint8_t id)
{
    bool ok = false;
    for (size_t i = 0; i < n; ++i) ok |= scs_status_byte(p, buf[i], id);
    return ok;
}
int main(void)
{
    uint8_t out[32];
    const uint8_t ping[] = {0xff, 0xff, 1, 2, 1, 0xfb};
    assert(scs_packet(out, sizeof out, 1, 1, NULL, 0) == sizeof ping);
    assert(memcmp(out, ping, sizeof ping) == 0);
    const uint8_t params[] = {42, 2, 0, 0, 0, 0, 0};
    const uint8_t move[] = {0xff, 0xff, 1, 9, 3, 42, 2, 0, 0, 0, 0, 0, 0xc6};
    assert(scs_packet(out, sizeof out, 1, 3, params, sizeof params) == sizeof move);
    assert(memcmp(out, move, sizeof move) == 0);
    assert(scs_packet(out, 5, 1, 1, NULL, 0) == 0);
    const uint8_t ack[] = {0xff, 0xff, 1, 2, 0, 0xfc};
    const uint8_t badsum[] = {0xff, 0xff, 1, 2, 0, 0xfd};
    const uint8_t error[] = {0xff, 0xff, 1, 2, 4, 0xf8};
    const uint8_t other[] = {0xff, 0xff, 2, 2, 0, 0xfb};
    scs_parser_t p = {0};
    assert(!feed(&p, ping, sizeof ping, 1)); /* eco no es confirmacion */
    assert(!feed(&p, move, sizeof move, 1));
    assert(!feed(&p, badsum, sizeof badsum, 1));
    assert(!feed(&p, error, sizeof error, 1));
    assert(!feed(&p, other, sizeof other, 1));
    assert(!feed(&p, ack, 3, 1));
    assert(feed(&p, ack + 3, 3, 1));
    uint16_t pos = 0;
    assert(scs_steering_position(0, 20, 40, 300, 500, 900, &pos) && pos == 500);
    assert(scs_steering_position(-10, 20, 40, 300, 500, 900, &pos) && pos == 400);
    assert(scs_steering_position(20, 20, 40, 300, 500, 900, &pos) && pos == 700);
    assert(scs_steering_position(90, 20, 40, 900, 500, 300, &pos) && pos == 300);
    assert(!scs_steering_position(0, 0, 40, 300, 500, 900, &pos));
    assert(!scs_steering_position(0, 20, 40, 300, 900, 500, &pos));
    puts("scs protocol and steering mapping: OK");
}

