/* Individual S288 FOC requests only. All wire fields are little-endian and rotor-side.
 * Convert output-equivalent SI quantities on the Linux side exactly once. */
#include "drive.h"
#include "link.h"
#include <math.h>
#include <string.h>

static int16_t s16(const uint8_t *p) {
    int16_t w;
    memcpy(&w, p, 2);
    return w;
}
static uint32_t word(const uint8_t *p) {
    uint32_t w;
    memcpy(&w, p, 4);
    return w;
}

unsigned drive_parse(DrivePlan *plan, const uint8_t *p, unsigned n, uint32_t owner, uint32_t seq,
                     uint32_t previous_seq, uint32_t now) {
    if (!seq || n < DRIVE_HEADER || word(p) != BRIDGE_MODEL || p[12] > MAX_NODES ||
        n != DRIVE_HEADER + p[12] * DRIVE_ITEM)
        return DRIVE_FORMAT;
    if (!owner || word(p + 4) != owner)
        return DRIVE_OWNER;
    if (now - word(p + 8) > MOTION_TTL_US || (previous_seq && (int32_t)(seq - previous_seq) <= 0))
        return DRIVE_STALE;
    uint16_t seen[3] = {0};
    for (unsigned j = 0; j < p[12]; ++j) {
        const uint8_t *v = p + DRIVE_HEADER + j * DRIVE_ITEM;
        unsigned bus = v[0] >> 4, id = v[0] & 15;
        if (bus < 1 || bus > 3 || id >= 15 || (seen[bus - 1] & (1u << id)))
            return DRIVE_FORMAT;
        seen[bus - 1] |= 1u << id;
        if (s16(v + 9) < 0 || s16(v + 11) < 0)
            return DRIVE_RANGE;
    }
    plan->count = p[12];
    plan->seq = seq;
    plan->accepted_us = now;
    memcpy(plan->item, p + DRIVE_HEADER, n - DRIVE_HEADER);
    return DRIVE_OK;
}
bool drive_effort_ok(const uint8_t *v, int32_t rotor, int16_t speed) {
    const float ratio = 70070.f / 243.f;
    const float turn = 6.28318530718f;
    int32_t pos;
    memcpy(&pos, v + 5, 4);
    const float qerr = (float)((int64_t)pos - rotor) * (turn / (32768.f * ratio));
    const float dv = (s16(v + 3) - (int)speed) * (turn / (2.56f * ratio));
    const float kp = s16(v + 9) * (ratio * ratio / 1280000.f);
    const float kd = s16(v + 11) * (ratio * ratio / 128000000.f);
    const float ff = s16(v + 1) * (ratio / 256000.f);
    /* S288 uses signed damping. Limit each term and the combined estimate
       at dispatch. Actual torque is not a measured safety guarantee. */
    const float p = kp * qerr, d = kd * dv;
    return fabsf(ff) <= .60f && fabsf(p) <= .60f && fabsf(d) <= .60f && fabsf(ff + p + d) <= .60f;
}
void drive_packet(uint8_t out[20], const uint8_t *v) {
    out[0] = 0xfe;
    out[1] = 0xee;
    out[2] = 0x90 | (v[0] & 15);
    out[3] = 0;
    memcpy(out + 4, v + 1, 12);
    uint32_t crc = s_crc(out, 16);
    memcpy(out + 16, &crc, 4);
}
