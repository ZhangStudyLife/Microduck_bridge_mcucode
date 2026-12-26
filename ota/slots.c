#include <stddef.h>
#include <string.h>
#include "slots.h"
#include "protocol.h"
#define READY 0x900d1042u
#define TRIED 0x75a81e01u
#define CONFIRMED 0xc011f18au
static Upload u;
void reset_upload(void) { memset(&u, 0, sizeof u); }
static uint32_t word(const void *p) {
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}
uint32_t check32(const void *data, unsigned n) {
    const uint8_t *b = data;
    uint32_t c = ~0u;
    /* Same CRC-32/ISO-HDLC as zlib. Two nibble lookups per byte keep
       validation short on the bootloader's 8 MHz clock. */
    static const uint32_t lut[16] = {0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
                                     0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
                                     0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
                                     0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu};
    while (n--) {
        c ^= *b++;
        c = (c >> 4) ^ lut[c & 15];
        c = (c >> 4) ^ lut[c & 15];
    }
    return ~c;
}
static uint32_t meta(uint32_t addr) { return addr == SLOT_A ? META_A : META_B; }
static Header header(uint32_t addr) {
    Header h;
    memcpy(&h, getptr(meta(addr)), sizeof h);
    if (h.ready != READY || h.board != BOARD || h.addr != addr || h.size < 512 || h.size > CAPACITY ||
        (h.size & 3u) || !h.generation || h.check != check32(&h, offsetof(Header, check)))
        return (Header){0};
    return h;
}
static int valid(Header h) {
    if (!h.addr)
        return 0;
    const uint8_t *p = getptr(h.addr);
    uint32_t sp = word(p), pc = word(p + 4);
    return sp > 0x20000000 && sp <= 0x200117f0 && !(sp & 7) && (pc & 1) && (pc & ~1u) >= h.addr + 256 &&
           (pc & ~1u) < h.addr + h.size && word(p + 28) == BOARD && word(p + 40) == h.addr &&
           check32(p, h.size) == h.crc;
}
static int mark(uint32_t addr, unsigned offset, uint32_t code) {
    return program(meta(addr) + offset, &code, 4) && word(getptr(meta(addr) + offset)) == code;
}
static Header active(void) {
    Header a = header(SLOT_A), b = header(SLOT_B);
    /* Try the newest confirmed image first. Only hash the backup on failure. */
    if (b.generation > a.generation) {
        Header tmp = a;
        a = b;
        b = tmp;
    }
    if (a.confirmed == CONFIRMED && valid(a))
        return a;
    if (b.confirmed == CONFIRMED && valid(b))
        return b;
    return (Header){0};
}
uint32_t choose(uint32_t confirm) {
    Header a = active();
    Header trial = header(a.addr == SLOT_A ? SLOT_B : SLOT_A);
    if (!a.addr && (!valid(trial) || (trial.attempt != ~0u && confirm != SLOT_A)))
        trial = header(SLOT_B);
    if (trial.generation > a.generation && valid(trial)) {
        if (trial.attempt == TRIED && confirm == trial.addr &&
            mark(trial.addr, offsetof(Header, confirmed), CONFIRMED))
            return trial.addr;
        if (trial.attempt == ~0u && mark(trial.addr, offsetof(Header, attempt), TRIED))
            return trial.addr;
    }
    return a.addr;
}
/* Little endian. Stop and wait. Pending image invalidated before first erase. */
int command_ab(const uint8_t *p, unsigned n, uint32_t reply[6]) {
    if (!n)
        return 1;
    switch (*p) {
    case 1: {
        if (n != 1)
            return 1;
        Header a = active();
        reply[0] = BOARD;
        reply[1] = a.addr;
        reply[2] = a.generation;
        reply[3] = u.offset;
        reply[4] = a.addr == SLOT_A ? SLOT_B : SLOT_A;
        reply[5] = CAPACITY;
        return 0;
    }
    case 2: {
        if (n != 17 || word(p + 1) != BOARD)
            return 1;
        Header a = active();
        uint32_t target = a.addr == SLOT_A ? SLOT_B : SLOT_A, size = word(p + 9);
        if (a.generation == 0xffffffffu || word(p + 5) != target || size < 512 || size > CAPACITY ||
            (size & 3))
            return 1;
        reset_upload();
        if (!erase_page(meta(target)))
            return 3;
        u = (Upload){target, size, word(p + 13), 0, a.generation + 1};
        return 0;
    }
    case 3: {
        if (!u.addr || n <= 5 || n > 133 || word(p + 1) != u.offset)
            return 2;
        unsigned len = n - 5;
        if ((len & 3) || len > u.total - u.offset || len > PAGE - u.offset % PAGE)
            return 1;
        uint32_t addr = u.addr + u.offset;
        if ((!(u.offset % PAGE) && !erase_page(addr)) || !program(addr, p + 5, len) ||
            memcmp(getptr(addr), p + 5, len)) {
            reset_upload();
            return 3;
        }
        u.offset += len;
        reply[3] = u.offset;
        return 0;
    }
    case 4: {
        if (n != 1 || !u.addr || u.offset != u.total)
            return 2;
        Header h = {u.addr ? BOARD : 0, u.addr, u.total, u.crc, u.gen, 0, ~0u, ~0u, ~0u};
        reset_upload();
        if (!valid(h))
            return 4;
        h.check = check32(&h, offsetof(Header, check));
        if (!program(meta(h.addr), &h, offsetof(Header, ready)) ||
            !mark(h.addr, offsetof(Header, ready), READY))
            return 3;
        return valid(header(h.addr)) ? 0 : 3;
    }
    case 5:
        return n == 1 && !u.addr ? 0 : 2;
    default:
        return 1;
    }
}

/* Only CRC-checked boot frames reach the flash transaction. now is 8 MHz. */
int boot_byte(uint8_t c, uint32_t now, uint8_t out[36]) {
    static uint8_t frame[144];
    static unsigned n;
    static uint32_t prev;
    if (now - prev > 800000)
        n = 0;
    prev = now;
    if (!n && c != 0xa5)
        return 0;
    if ((n == 1 && c != 0x5a) || (n == 2 && c != 0x20)) {
        n = c == 0xa5;
        return 0;
    }
    frame[n++] = c;
    if (n < 4)
        return 0;
    if (!frame[3] || frame[3] > 133) {
        n = 0;
        return 0;
    }
    if (n != frame[3] + 10u)
        return 0;
    uint16_t sum;
    memcpy(&sum, frame + n - 2, 2);
    n = 0;
    if (sum != crc16(frame + 2, frame[3] + 6))
        return 0;
    uint32_t reply[6] = {0}, seq;
    uint8_t payload[26];
    payload[0] = frame[8];
    payload[1] = command_ab(frame + 8, frame[3], reply);
    memcpy(payload + 2, reply, 24);
    memcpy(&seq, frame + 4, 4);
    pack(out, 0x21, seq, payload, 26);
    return 1;
}
