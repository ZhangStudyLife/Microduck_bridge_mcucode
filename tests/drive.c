#include "link.h"
#include "query.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void) {
    DrivePlan plan = {0};
    const uint32_t ticket = 77;
    uint8_t body[MAX_DRIVE_BYTES] = {0x4d, 0x44, 0x42, 0x31, 77, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 15};
    uint8_t data[20], encoded[MAX_DRIVE_BYTES + 10];
    for (unsigned i = 0; i < 15; i++) {
        uint8_t *item = body + 13 + i * 13;
        item[0] = 16 + i;
        drive_packet(data, item);
        assert(!memcmp(data, request[i], 20));
    }
    assert(drive_parse(&plan, body, sizeof(body), ticket, 1, 0, 5) == DRIVE_OK && plan.count == 15);
    assert(drive_parse(&plan, body, sizeof(body) - 1, ticket, 2, 0, 5) == DRIVE_FORMAT);
    assert(drive_parse(&plan, body, sizeof(body), 0, 1, 0, 5) == DRIVE_OWNER);
    assert(drive_parse(&plan, body, sizeof(body), ticket, 1, 1, 5) == DRIVE_STALE);
    assert(drive_parse(&plan, body, sizeof(body), ticket, 2, 1, MOTION_TTL_US) == DRIVE_STALE);
    body[13] = 17;
    assert(drive_parse(&plan, body, sizeof(body), ticket, 1, 0, 5) == DRIVE_FORMAT);
    body[13] = 31;
    assert(drive_parse(&plan, body, sizeof(body), ticket, 1, 0, 5) == DRIVE_FORMAT);
    body[13] = 16;
    memcpy(encoded, "\xa5\x5a\x40\xd0\x01\0\0\0", 8);
    memcpy(encoded + 8, body, sizeof(body));
    uint16_t crc = crc16(encoded + 2, sizeof(body) + 6);
    memcpy(encoded + 8 + sizeof(body), &crc, 2);
    Parser parser = {0};
    for (unsigned i = 0; i < sizeof(encoded); i++)
        assert(parse(&parser, encoded[i], 100 + i) == (i == sizeof(encoded) - 1 ? LINK_DRIVE : 0));
    uint8_t out[REPLY_LIMIT + 10], feedback[REPLY_LIMIT] = {0};
    assert(pack(out, 0x43, 1, feedback, sizeof(feedback)) == 244);
    assert(!pack(out, 0x43, 1, feedback, sizeof(feedback) + 1));
    encoded[2] = 0x42;
    crc = crc16(encoded + 2, sizeof(body) + 6);
    memcpy(encoded + 8 + sizeof(body), &crc, 2);
    for (unsigned i = 0; i < sizeof(encoded); i++)
        assert(parse(&parser, encoded[i], 500 + i) == (i == sizeof(encoded) - 1 ? LINK_DRIVE : 0));
    const uint8_t item[] = {0x1a, 0x24, 0, 0xeb, 0, 0x2e, 0x96, 0x12, 0, 15, 0, 38, 0};
    const uint8_t expected[] = {0xfe, 0xee, 0x9a, 0, 0x24, 0, 0xeb, 0,    0x2e, 0x96,
                                0x12, 0,    15,   0, 38,   0, 0x65, 0x7b, 0xd6, 0xec};
    drive_packet(data, item);
    assert(!memcmp(data, expected, 20));
    assert(drive_effort_ok(item, 0x12962e, 235));
    assert(!drive_effort_ok(item, 0, 235));
    assert(!drive_effort_ok(item, INT32_MIN, 0));
    /* 8 degree tracking error with Kp=45 and Kd=132 at +/-2.7 rad/s.
       The damping term offsets P when braking, adds to P when accelerating. */
    uint8_t braking[13] = {0x1a};
    uint32_t angle = 209974;
    memcpy(braking + 5, &angle, 4);
    braking[9] = 45;
    braking[11] = 132;
    assert(drive_effort_ok(braking, 0, 317));
    assert(!drive_effort_ok(braking, 0, -317));
    assert(!drive_effort_ok(braking, -350000, 700));
    puts("15 individual zero-torque frames, PD reference, TTL wrap, replay, invalid IDs, effort and maximum "
         "group OK");
}
