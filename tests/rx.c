#include "rx.h"
#include <assert.h>
#include <stdio.h>

static uint8_t ring[RX_CAPACITY], copy[RX_CAPACITY];
static RxPosition tail, producer;
static unsigned during_copy, calls, retry_at;
static int sample(RxPosition *p) {
    if (++calls == retry_at)
        return 0;
    if (calls == 2)
        producer.bytes += during_copy;
    *p = producer;
    return 1;
}
static int take(unsigned extra, unsigned retry) {
    during_copy = extra;
    retry_at = retry;
    calls = 0;
    return rx_take(&tail, ring, copy, sample);
}
int main(void) {
    for (unsigned i = 0; i < RX_CAPACITY; ++i)
        ring[i] = (uint8_t)(i ^ (i >> 8));
    assert(take(0, 0) == 0);
    producer.bytes = RX_CAPACITY;
    assert(take(0, 0) == RX_CAPACITY && !memcmp(copy, ring, sizeof(copy)));
    producer.bytes += RX_CAPACITY + 1;
    assert(take(0, 0) == -1 && take(0, 0) == 0);
    producer.bytes += 2 * RX_CAPACITY;
    assert(take(0, 0) == -1);
    producer.gaps++;
    assert(take(0, 0) == -1 && take(0, 0) == 0);
    producer.bytes += 100;
    assert(take(0, 1) == 0 && take(0, 2) == 0);
    assert(take(20, 0) == 100 && take(0, 0) == 20);
    producer.bytes += RX_CAPACITY - 1;
    assert(take(2, 0) == -1 && take(0, 0) == 0);
    tail.bytes = UINT32_MAX - 9;
    producer.bytes = 20;
    assert(take(0, 0) == 30);
    assert(!memcmp(copy, ring + RX_CAPACITY - 10, 10) && !memcmp(copy + 10, ring, 20));
    puts("RX DMA: full ring, lost laps, interrupted copy, retry, uint32 wrap OK");
}
