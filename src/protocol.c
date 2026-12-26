#include "link.h"
#include <string.h>
uint16_t crc16(const uint8_t *p, unsigned n) {
    uint16_t v = 0xffff;
    while (n--) {
        uint16_t x = (v >> 8) ^ *p++;
        x ^= x >> 4;
        v = (uint16_t)((v << 8) ^ (x << 12) ^ (x << 5) ^ x);
    }
    return v;
}
static uint32_t u32(const void *p) {
    uint32_t x;
    memcpy(&x, p, 4);
    return x;
}
unsigned pack(uint8_t *out, uint8_t type, uint32_t seq, const void *payload, unsigned length) {
    if (length > (type == 0x43 ? REPLY_LIMIT : LIMIT))
        return 0;
    out[0] = 0xa5;
    out[1] = 0x5a;
    out[2] = type;
    out[3] = (uint8_t)length;
    memcpy(out + 4, &seq, 4);
    memcpy(out + 8, payload, length);
    uint16_t crc = crc16(out + 2, length + 6);
    memcpy(out + 8 + length, &crc, 2);
    return length + 10;
}
void encode_imu(uint8_t data[46], uint32_t stamp, uint8_t flags, const float *q, const float *g,
                const float *a) {
    memcpy(data, &stamp, 4);
    data[4] = flags;
    data[5] = 10;
    memcpy(data + 6, q, 16);
    memcpy(data + 22, g, 12);
    memcpy(data + 34, a, 12);
}
/* All handlers see only complete CRC-checked frames. */
int parse(Parser *p, uint8_t c, uint32_t now) {
    if (p->used && (int32_t)(now - p->deadline) > 0) {
        p->used = 0;
        p->resync++;
    }
    p->deadline = now + 2000;
    if (!p->used && c != 0xa5) {
        p->skip++;
        return 0;
    }
    if (p->used == 1 && c != 0x5a) {
        p->used = c == 0xa5;
        p->skip++;
        return 0;
    }
    p->buf[p->used++] = c;
    if (p->used < 4)
        return 0;
    unsigned n = p->buf[3];
    if (n > ((p->buf[2] == 0x40 || p->buf[2] == 0x42) ? MAX_DRIVE_BYTES : LIMIT)) {
        p->len++;
        p->used = 0;
        return 0;
    }
    if (p->used < n + 10)
        return 0;
    p->used = 0;
    uint16_t sum;
    memcpy(&sum, p->buf + 8 + n, 2);
    if (sum != crc16(p->buf + 2, n + 6)) {
        p->crc++;
        return 0;
    }
    if (n == 1 && p->buf[2] == 0x10)
        return LINK_LEGACY;
    if (n == 12 && p->buf[2] == 0x38 && u32(p->buf + 8) == BRIDGE_MODEL)
        return LINK_CONTROL;
    if (n >= 4 && u32(p->buf + 8) == BRIDGE_MODEL) {
        if ((p->buf[2] == 0x40 || p->buf[2] == 0x42) && n >= DRIVE_HEADER)
            return LINK_DRIVE;
        if (p->buf[2] == 0x3c && n == 4)
            return LINK_BUS_INFO;
        if (p->buf[2] == 0x44 && n == 8)
            return LINK_DRIVE;
        if (p->buf[2] == 0x3a && n == 4)
            return LINK_SAMPLE;
        if (p->buf[2] == 0x02 && n == 4)
            return LINK_HELLO;
        if (p->buf[2] == 0x04 && n == 12)
            return LINK_PREPARE;
        if (p->buf[2] == 0x06 && n == 8)
            return LINK_COMMIT;
    }
    uint32_t seq = u32(p->buf + 4);
    bool ok = p->buf[2] == 0x30 && n == 8 && p->buf[8] == 1 && p->buf[9] <= 1 &&
              (p->buf[9] == 1 ? p->buf[10] < 4 : p->buf[10] == 0) && !p->buf[11];
    bool update = p->buf[2] == 0x32 && n == 8 && u32(p->buf + 8) == 0x3142444d;
    ok |= update;
    if (!ok) {
        p->denied++;
        return 0;
    }
    uint32_t deadline = u32(p->buf + 12);
    int32_t ttl = (int32_t)(deadline - now);
    if (ttl <= 0 || ttl > 100000) {
        p->expired++;
        return 0;
    }
    if (p->good && (int32_t)(seq - p->last) <= 0 && (uint32_t)(now - p->last_rx) < 500000) {
        p->seq++;
        return 0;
    }
    p->last = seq;
    p->last_rx = now;
    p->good++;
    if (update)
        return 3;
    return 1 + p->buf[9];
}
uint32_t s_crc(const uint8_t *p, int n) {
    uint32_t crc = 0xffffffff;
    while (n > 0) {
        uint32_t w;
        memcpy(&w, p, 4);
        p += 4;
        n -= 4;
        crc ^= w;
        for (int i = 0; i < 32; i++)
            crc = (crc << 1) ^ ((crc >> 31) * 0x04c11db7u);
    }
    return crc;
}
