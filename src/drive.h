#pragma once
#include <stdint.h>
#include <stdbool.h>
#define MAX_NODES 15u
#define DRIVE_HEADER 13u
#define DRIVE_ITEM 13u
#define MAX_DRIVE_BYTES (DRIVE_HEADER + DRIVE_ITEM * MAX_NODES)
#define MOTION_TTL_US 30000u
typedef struct {
    uint32_t seq, accepted_us;
    uint8_t count, with_imu;
    uint8_t item[MAX_NODES][DRIVE_ITEM];
} DrivePlan;

enum {
    DRIVE_OK,
    DRIVE_FORMAT,
    DRIVE_OWNER,
    DRIVE_STALE,
    DRIVE_FEEDBACK,
    DRIVE_RANGE,
    DRIVE_BUSY,
    DRIVE_ABORTED,
    DRIVE_MISSING
};
unsigned drive_parse(DrivePlan *plan, const uint8_t *p, unsigned n, uint32_t owner, uint32_t seq,
                     uint32_t previous_seq, uint32_t now);
bool drive_effort_ok(const uint8_t *item, int32_t rotor, int16_t speed);
void drive_packet(uint8_t frame[20], const uint8_t *item);
