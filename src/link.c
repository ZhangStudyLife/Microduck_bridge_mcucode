#include "link.h"
#include <string.h>
#include "revision.h"

const uint32_t rates[BAUD_COUNT] = {3000000, 2000000, 1000000, 6000000, 4000000, 921600, 460800, 115200};
static uint32_t word(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}
static int supported(uint32_t val) {
    for (unsigned i = 0; i < BAUD_COUNT; i++)
        if (rates[i] == val)
            return 1;
    return 0;
}
unsigned link_frame(Link *s, const Parser *p, int op, uint32_t now, int busy, uint32_t health, uint32_t slot,
                    uint32_t generation, uint32_t confirmed, uint8_t *out) {
    uint32_t seq = word(p->buf + 4);
    if (!seq)
        return 0;
    if (op == LINK_HELLO) {
        s->hello_seq = seq;
        s->hello_time = now;
        uint32_t reply[12 + BAUD_COUNT] = {
            BRIDGE_MODEL, WIRE_VERSION, FIRMWARE_VERSION, BUILD_REV, s->current, s->phase,
            now,          slot,         generation,       confirmed, health,     BAUD_COUNT};
        memcpy(reply + 12, rates, sizeof(rates));
        return pack(out, 0x03, seq, reply, sizeof(reply));
    }
    uint32_t baud = word(p->buf + 12);
    unsigned result = 0;
    if (op == LINK_PREPARE) {
        if (!supported(baud))
            result = 1;
        else if (busy || s->phase != LINK_STABLE)
            result = 2;
        else if (!s->hello_seq || word(p->buf + 16) != s->hello_seq || now - s->hello_time > 500000u)
            result = 3;
        else {
            s->hello_seq = 0;
            s->old = s->current;
            s->token = seq;
            s->next = baud;
            s->deadline = now + 100000u;
            s->phase = LINK_DRAIN;
        }
    } else if (op == LINK_COMMIT) {
        if (s->phase == LINK_TRIAL && s->token == seq && baud == s->current &&
            (int32_t)(s->deadline - now) > 0) {
            s->phase = LINK_STABLE;
            s->committed = seq;
        } else if (s->phase != LINK_STABLE || seq != s->committed || baud != s->current)
            result = 3;
    } else
        return 0;
    uint32_t reply[] = {BRIDGE_MODEL, baud, result};
    return pack(out, op == LINK_PREPARE ? 0x05 : 0x07, seq, reply, sizeof(reply));
}
uint32_t link_poll(Link *s, uint32_t now, int tx_done) {
    if (s->phase == LINK_STABLE)
        return 0;
    if (s->phase == LINK_DRAIN) {
        if ((int32_t)(now - s->deadline) >= 0)
            s->phase = LINK_STABLE;
        else if (tx_done) {
            s->phase = LINK_GUARD;
            s->deadline = now + 40000;
        }
        return 0;
    }
    if ((int32_t)(now - s->deadline) < 0)
        return 0;
    if (s->phase == LINK_GUARD) {
        s->phase = LINK_TRIAL;
        s->deadline = now + 1500000;
        s->current = s->next;
    } else {
        s->phase = LINK_STABLE;
        s->current = s->old;
        s->token = 0;
    }
    s->hello_seq = 0;
    return s->current;
}
