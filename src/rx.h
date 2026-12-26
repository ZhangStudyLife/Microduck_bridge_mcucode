#pragma once
#include <stdint.h>
#include <string.h>

enum { RX_CAPACITY = 2048 };
typedef struct {
    uint32_t bytes, gaps;
} RxPosition;

/* The DMA writer can lap us even during memcpy. Parse only a verified
   snapshot. Negative means data loss, zero means empty or retry later. */
static inline int rx_take(RxPosition *tail, const uint8_t *ring, uint8_t *out,
                          int (*snapshot)(RxPosition *)) {
    RxPosition head, after;
    if (!snapshot(&head))
        return 0;
    uint32_t n = head.bytes - tail->bytes;
    if (head.gaps != tail->gaps || n > RX_CAPACITY) {
        *tail = head;
        return -1;
    }
    if (!n)
        return 0;
    unsigned offset = tail->bytes % RX_CAPACITY;
    unsigned first = RX_CAPACITY - offset;
    if (first > n)
        first = n;
    memcpy(out, ring + offset, first);
    memcpy(out + first, ring, n - first);
    if (!snapshot(&after))
        return 0;
    if (after.gaps != tail->gaps || after.bytes - tail->bytes > RX_CAPACITY) {
        *tail = after;
        return -1;
    }
    *tail = head;
    return (int)n;
}
