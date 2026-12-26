#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "drive.h"
#include <stddef.h>
#define LIMIT 180u
#define REPLY_LIMIT 234u
typedef struct {
    uint32_t good, crc, len, skip, seq, expired, denied, resync;
    uint32_t last, deadline, last_rx;
    uint16_t used;
    uint8_t buf[MAX_DRIVE_BYTES + 10];
} Parser;
uint16_t crc16(const uint8_t *p, unsigned n);
unsigned pack(uint8_t *out, uint8_t type, uint32_t seq, const void *payload, unsigned length);
int parse(Parser *p, uint8_t c, uint32_t now);
void encode_imu(uint8_t data[46], uint32_t stamp, uint8_t flags, const float *q, const float *g,
                const float *a);
uint32_t s_crc(const uint8_t *p, int n);
