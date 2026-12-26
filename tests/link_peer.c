/* POSIX test transport. Uses the same parser and negotiation code as the MCU. */
#include "link.h"
#include <string.h>
static Link state;
static Parser parser;
void init_peer(uint32_t rate) {
    state = (Link){.current = rate};
    parser = (Parser){0};
}
uint32_t active_rate(uint32_t now) {
    link_poll(&state, now, 1);
    return state.current;
}
unsigned transact(uint32_t now, uint32_t baud, const uint8_t *data, unsigned len, uint8_t *out) {
    if (active_rate(now) != baud)
        return 0;
    int op = 0;
    for (unsigned k = 0; k < len; k++) {
        op = parse(&parser, data[k], now);
        if (op == LINK_CONTROL) {
            uint32_t seq, token;
            memcpy(&seq, parser.buf + 4, 4);
            memcpy(&token, parser.buf + 16, 4);
            if (!token || token != state.hello_seq || parser.buf[12] != 0)
                return 0;
            state.hello_seq = 0;
            uint32_t status[34] = {BRIDGE_MODEL, 0, 0, 100};
            return pack(out, 0x39, seq, status, sizeof(status));
        }
        if (op == LINK_SAMPLE) {
            uint32_t seq, age = 420;
            float q[] = {1, 0, 0, 0}, g[] = {0, 0, 90}, a[] = {0, 0, 1};
            uint8_t data[54];
            encode_imu(data, now - age, 3, q, g, a);
            memcpy(&seq, parser.buf + 4, 4);
            memcpy(data + 46, &now, 4);
            memcpy(data + 50, &age, 4);
            return pack(out, 0x3b, seq, data, 54);
        }
        if (op >= LINK_HELLO) {
            unsigned n = link_frame(&state, &parser, op, now, 0, 0, 0x08003000, 12, 0xc011f18a, out);
            link_poll(&state, now, 1);
            return n;
        }
    }
    return 0;
}
