#pragma once
#include "at32f402_405.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <math.h>
#define MHZ 216u
static inline uint32_t cyc(void) { return DWT->CYCCNT; }
static inline uint32_t us(void) { return TMR2->cval; }
void delay_us(uint32_t n);
void fail(uint32_t code);
void wake(void);
void power_down(void);
void sensor_task(void *);
void motor_task(void *);
void host_task(void *);

extern TaskHandle_t sensor, servo, host;
typedef struct {
    uint32_t count, peak;
    uint64_t sum;
} Stat;
static inline void record(volatile Stat *p, uint32_t ticks) {
    if (ticks > p->peak)
        p->peak = ticks;
    p->sum += ticks;
    p->count++;
}
typedef struct {
    uint32_t fault, boot, clock, clock_source, hext_cycles, ticks, last_us, busy_permil;
    uint32_t stack_imu, stack_servo, stack_host;
    uint32_t stack_control, stack_idle, stack_msp;
    uint32_t id, samples, edges, missed, overruns, dma_err, bad_config, clip, stalls;
    uint32_t period_min, period_max, calibrated, cal_bad, valid, health, sample_us;
    float bias[3], g[3], a[3], q[4], temp;
} Status;
extern volatile Status st;
typedef struct {
    uint32_t code, revision, slot, task, ticks, pc, lr, msp, psp, cfsr, hfsr, bfar, mmfar;
    uint32_t stack_imu, stack_servo, stack_host, stack_control, stack_idle, stack_msp;
} FaultRecord;
extern FaultRecord previous_fault;
extern volatile uint32_t publish_hz;
extern volatile Stat acquire, dispatch, compute, total;
void host_send(void);
void host_tx_timer(void);
void motor_watchdog(void);
void motor_quarantine(void);
unsigned motor_snapshot(uint8_t *data, unsigned page);
extern volatile uint32_t imu_beat, motor_beat, host_beat, bus_disabled;
enum { STUCK_IMU = 1u << 8, STUCK_MOTOR = 1u << 9 };
void host_joints(const uint8_t *data, unsigned length);
void reboot(uint32_t reason);
unsigned motor_request(unsigned seconds, uint32_t owner);
unsigned motor_submit(const uint8_t *payload, unsigned len, uint32_t seq, uint32_t now, unsigned with_imu);
unsigned motor_diagnostics(uint8_t *out);
void host_drive_reply(uint32_t seq, unsigned result, uint32_t accepted_us, uint32_t sent_us,
                      const uint8_t *group, unsigned size, unsigned with_imu);
unsigned motor_state(void);
unsigned imu_request(unsigned operation);
extern volatile uint32_t calibration_op;
