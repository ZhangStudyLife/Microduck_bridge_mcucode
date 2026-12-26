/* Host NOR model with page erase, word programming, and injected resets. */
#include "slots.h"
#include <string.h>
#include <stdio.h>
#include <setjmp.h>
#include <assert.h>
#include <stdlib.h>
#define BASE 0x08000000u
static uint8_t flash[131072];
#ifndef SERIAL_TEST
static uint8_t save[131072], img[2][CAPACITY];
static uint32_t size[2], rep[6];
static int trial;
#endif
static jmp_buf power;
static int cut = -1, count;
static uint8_t *ptr(uint32_t a) {
    assert(a >= SLOT_A && a < META_B + PAGE);
    return flash + (a - BASE);
}
const void *getptr(uint32_t a) { return ptr(a); }
int erase_page(uint32_t a) {
    assert(!(a % PAGE));
    if (++count == cut) {
        memset(ptr(a), 255, 367);
        longjmp(power, 1);
    }
    memset(ptr(a), 255, PAGE);
    return 1;
}
int program(uint32_t a, const void *buf, unsigned n) {
    assert(!(a % 4) && !(n % 4));
    const uint8_t *v = buf;
    for (unsigned i = 0; i < n; i += 4) {
        uint8_t *p = ptr(a + i);
        for (unsigned k = 0; k < 4; k++)
            assert((p[k] & v[i + k]) == v[i + k]);
        if (++count == cut) {
            memcpy(p, v + i, 2);
            longjmp(power, 1);
        }
        memcpy(p, v + i, 4);
    }
    return 1;
}
#ifdef SERIAL_TEST
void load_factory(const uint8_t *data, unsigned n) {
    assert(n == 0x1f800);
    memset(flash, 0xff, sizeof(flash));
    memcpy(flash, data, n);
    reset_upload();
}
#else
static void put(uint8_t *p, uint32_t x) { memcpy(p, &x, 4); }
static int send(int slot, int corrupt) {
    uint8_t body[133] = {2};
    uint32_t base = slot ? SLOT_B : SLOT_A;
    put(body + 1, BOARD);
    put(body + 5, base);
    put(body + 9, size[slot]);
    put(body + 13, check32(img[slot], size[slot]));
    int e = command_ab(body, 17, rep);
    if (e)
        return e;
    body[0] = 3;
    put(body + 1, 8);
    assert(command_ab(body, 9, rep) == 2);
    for (unsigned i = 0; i < size[slot]; i += 128) {
        unsigned n = size[slot] - i;
        if (n > 128)
            n = 128;
        put(body + 1, i);
        memcpy(body + 5, img[slot] + i, n);
        if (corrupt && !i)
            body[41] ^= 128;
        assert(command_ab(body, n + 5, rep) == 0 && rep[3] == i + n);
    }
    body[0] = 4;
    return command_ab(body, 1, rep);
}
int main(void) {
    for (int i = 0; i < 2; i++) {
        FILE *f = fopen(i ? "build/B/bridge.bin" : "build/A/bridge.bin", "rb");
        assert(f);
        size[i] = fread(img[i], 1, CAPACITY, f);
        assert(fgetc(f) == EOF);
        fclose(f);
        assert(size[i] > 512 && !(size[i] & 3));
    }
    memset(flash, 255, sizeof(flash));
    assert(choose(0) == 0);
    assert(!send(0, 0));
    assert(choose(0) == SLOT_A);
    assert(choose(SLOT_A) == SLOT_A && choose(0) == SLOT_A);
    assert(send(0, 0) == 1);
    assert(send(1, 1) == 4 && choose(0) == SLOT_A);
    memcpy(save, flash, sizeof(flash));
    count = 0;
    assert(!send(1, 0));
    assert(choose(0) == SLOT_B);
    assert(choose(0) == SLOT_A);
    count = 0;
    assert(!send(1, 0));
    assert(choose(0) == SLOT_B);
    assert(choose(SLOT_B) == SLOT_B);
    assert(choose(0) == SLOT_B);
    int operations = count;
    assert(send(1, 0) == 1);
    ptr(SLOT_B)[500] ^= 1;
    assert(choose(0) == SLOT_A);
    volatile int passed = 0;
    for (trial = 1; trial <= operations; trial++) {
        memcpy(flash, save, sizeof(flash));
        reset_upload();
        count = 0;
        cut = trial;
        if (!setjmp(power)) {
            assert(!send(1, 0));
            assert(choose(0) == SLOT_B);
            assert(choose(SLOT_B) == SLOT_B);
            abort();
        }
        cut = -1;
        reset_upload();
        assert(!memcmp(ptr(SLOT_A), img[0], size[0]));
        uint32_t boot = choose(0);
        if (boot == SLOT_B) {
            assert(!memcmp(ptr(SLOT_B), img[1], size[1]));
            assert(choose(0) == SLOT_A);
        } else
            assert(boot == SLOT_A);
        for (int i = 0x1f800; i < 131072; i++)
            assert(flash[i] == 255);
        passed++;
    }
    printf("OTA A=%u B=%u bytes | trial, confirm, rollback, corruption, active-slot refusal, offset and "
           "reserved pages OK; %d injected partial operations passed out of %d candidate boundaries.\n",
           size[0], size[1], passed, operations);
}
#endif
