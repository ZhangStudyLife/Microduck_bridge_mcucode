#pragma once
#include "protocol.h"
#define BRIDGE_MODEL 0x3142444du /* MDB1 */
#define WIRE_VERSION 0x00010003u
#define FIRMWARE_VERSION 0x00000501u
#define DEFAULT_BAUD 3000000u
#define BAUD_COUNT 8u
/* HELLO is independent of clock sync, streaming and IMU health. */
enum {
    LINK_HELLO = 4,
    LINK_PREPARE,
    LINK_COMMIT,
    LINK_CONTROL,
    LINK_LEGACY,
    LINK_SAMPLE,
    LINK_DRIVE,
    LINK_BUS_INFO
};
enum { LINK_STABLE, LINK_DRAIN, LINK_GUARD, LINK_TRIAL };
typedef struct {
    uint32_t current, old, next, token, deadline, hello_seq, hello_time, committed;
    unsigned phase;
} Link;
extern const uint32_t rates[BAUD_COUNT];
unsigned link_frame(Link *s, const Parser *p, int op, uint32_t now, int busy, uint32_t health, uint32_t slot,
                    uint32_t generation, uint32_t confirmed, uint8_t *out);
uint32_t link_poll(Link *s, uint32_t now, int tx_done);
