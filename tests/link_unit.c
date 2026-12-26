#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "link.h"
static Link s;
static Parser p;
static unsigned op(uint8_t kind, uint32_t seq, uint32_t rate, uint32_t key, uint32_t now, int busy) {
    uint32_t arg[] = {BRIDGE_MODEL, rate, key};
    uint8_t b[200], v[200];
    unsigned n = pack(b, kind, seq, arg, kind == 2 ? 4 : kind == 4 ? 12 : 8);
    int k = 0;
    for (unsigned i = 0; i < n; i++)
        k = parse(&p, b[i], now);
    assert(k >= LINK_HELLO);
    unsigned w = link_frame(&s, &p, k, now, busy, 1, 0, 0, 0, v);
    if (!seq) {
        assert(!w);
        return 0;
    }
    assert(w >= 22 && v[2] == kind + 1);
    return v[16];
}
int main(void) {
    uint32_t t = 0xffffc000;
    for (unsigned i = 0; i < BAUD_COUNT; i++) {
        uint32_t r = rates[i];
        s = (Link){.current = DEFAULT_BAUD};
        assert(56u * 10 * 100 <= r * 6 / 10); /* worst case at 100 Hz under 60% */
        op(2, 55, 0, 0, t, 0);
        assert(op(4, 56, 12345, 55, t, 0) == 1);
        assert(op(4, 56, r, 55, t, 1) == 2);
        assert(op(4, 56, r, 99, t, 0) == 3);
        assert(op(4, 56, r, 55, t + 501000, 0) == 3);
        assert(!op(4, 56, r, 55, t, 0));
        assert(!link_poll(&s, t + 1200, 0) && s.phase == LINK_DRAIN);
        assert(!link_poll(&s, t + 1201, 1) && s.phase == LINK_GUARD);
        assert(!link_poll(&s, t + 41200, 1));
        assert(link_poll(&s, t + 41201, 1) == r);
        assert(op(6, 57, r, 0, t + 50000, 0) == 3);
        assert(!op(6, 56, r, 0, t + 60000, 0));
        assert(!op(6, 56, r, 0, t + 60001, 0));
        assert(!link_poll(&s, t + 2000000, 1) && s.current == r && s.phase == LINK_STABLE);
        op(2, 100, 0, 0, t, 0);
        assert(!op(4, 101, DEFAULT_BAUD, 100, t, 0));
        link_poll(&s, t, 1);
        link_poll(&s, t + 50000, 1);
        assert(link_poll(&s, t + 1560000, 1) == r);
        assert(s.phase == LINK_STABLE && s.current == r);
        assert(op(6, 101, DEFAULT_BAUD, 0, t + 1600000, 0) == 3);
    }
    uint8_t packet[20];
    uint32_t v = BRIDGE_MODEL;
    for (unsigned bit = 0; bit < 112; bit++) {
        Parser x = {0};
        unsigned len = pack(packet, 2, 3, &v, 4);
        packet[bit / 8] ^= 1U << (bit % 8);
        for (unsigned j = 0; j < len; j++)
            assert(!parse(&x, packet[j], t));
    }
    puts("link: 8 rates, wrap, busy, stale token, drain/guard, duplicate confirm, timeout, 112 corruptions "
         "passed");
}
