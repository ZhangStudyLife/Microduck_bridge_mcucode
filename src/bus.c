/* S288 half-duplex DMA. Discovery always uses zero torque. */
#include "bridge.h"
#include "query.h"
#include "protocol.h"
typedef struct {
    usart_type *u;
    gpio_type *g;
    uint32_t pin;
    unsigned mux;
    dma_type *dma;
    dma_channel_type *rx, *tx;
    dmamux_channel_type *rm, *tm;
    uint32_t req, mask;
    IRQn_Type irq, drq;
} Bus;
static const Bus b[] = {
    {USART1, GPIOA, 9, 7, DMA1, DMA1_CHANNEL3, DMA1_CHANNEL4, DMA1MUX_CHANNEL3, DMA1MUX_CHANNEL4,
     DMAMUX_DMAREQ_ID_USART1_RX, 0xff00, USART1_IRQn, DMA1_Channel3_IRQn},
    {USART2, GPIOA, 8, 8, DMA1, DMA1_CHANNEL5, DMA1_CHANNEL6, DMA1MUX_CHANNEL5, DMA1MUX_CHANNEL6,
     DMAMUX_DMAREQ_ID_USART2_RX, 0xff0000, USART2_IRQn, DMA1_Channel5_IRQn},
    {USART3, GPIOB, 10, 7, DMA2, DMA2_CHANNEL1, DMA2_CHANNEL2, DMA2MUX_CHANNEL1, DMA2MUX_CHANNEL2,
     DMAMUX_DMAREQ_ID_USART3_RX, 0xff, USART3_IRQn, DMA2_Channel1_IRQn}};
typedef struct {
    uint32_t tries, ok, timeout, short_rx, uart_error, crc_error, bad_id, late, streak;
    uint32_t first_out, min_out, max_out, max_step, high_temp, min_v, max_v, fault, warn, prot;
    uint32_t nbyte, sts;
    uint8_t last[28], bad[28];
} Feedback;
volatile Feedback motor[3][15];
volatile Stat rtt[3], turn[3], round_cost, dma_turn, onwire, launch_guard;
volatile uint32_t armed[3];
volatile struct {
    uint32_t count, bus, id, round, status, rx_size, tx_left, prep_cycles, turnaround_cycles, duration_cycles,
        rx_finished, imu_samples;
} last_loss;
/* Only an explicitly requested stream can run beyond the timed diagnostic window.
 * Without new groups even a streaming controller loses power after 500 ms. */
enum { STREAM_SESSION = 255 };
static volatile unsigned requested_seconds;
volatile struct {
    uint32_t state, stop_reason, rounds, detected[3], baud_divisor[3], started_us, finished_us, late_rounds;
    uint32_t low_at_tx[3], idle_high[3], released_high[3], tx_remaining[3];
} run;
static volatile uint32_t until, alive, abort_now;
static volatile unsigned timer_armed;
volatile uint32_t bus_disabled;
static uint8_t rxbuf[3][28];
static volatile uint32_t start[3], sw[3], end[3], active[3];
static volatile uint32_t owner_request, drive_owner, queued_seq;
static uint32_t accepted_seq, first_tx, last_drive, expiry_count, bad_plans;
static DrivePlan queued, live;
static uint16_t fresh[3];
static uint8_t tx_control[3][20];
static bool responding;
static unsigned rejection;

unsigned motor_submit(const uint8_t *payload, unsigned len, uint32_t seq, uint32_t now, unsigned with_imu) {
    if (!drive_owner || abort_now || run.state != 1)
        return DRIVE_OWNER;
    if (queued_seq)
        return DRIVE_BUSY;
    uint32_t owner = drive_owner;
    unsigned status = drive_parse(&queued, payload, len, owner, seq, accepted_seq, now);
    if (status)
        return status;
    /* The motor task can close the session during parsing. Publish the ticket
       in the same critical section as the final check. */
    taskENTER_CRITICAL();
    if (owner != drive_owner || abort_now || run.state != 1) {
        taskEXIT_CRITICAL();
        return DRIVE_ABORTED;
    }
    queued.with_imu = with_imu;
    accepted_seq = seq;
    __DMB();
    queued_seq = seq;
    taskEXIT_CRITICAL();
    xTaskNotifyGive(servo);
    return DRIVE_OK;
}

/* Check every endpoint against the last completed round before any nonzero transmission. */
static unsigned validate_plan(const DrivePlan *plan) {
    if (us() - plan->accepted_us > MOTION_TTL_US)
        return DRIVE_STALE;
    for (unsigned i = 0; i < plan->count; i++) {
        const uint8_t *v = plan->item[i];
        unsigned j = (v[0] >> 4) - 1, id = v[0] & 15;
        if (!(fresh[j] & (1u << id)) || (bus_disabled & (1u << j)))
            return DRIVE_FEEDBACK;
        const volatile Feedback *f = &motor[j][id];
        if (f->fault || f->warn || (f->last[2] & 0xf0) != 0x10)
            return DRIVE_FEEDBACK;
        int32_t rotor;
        int16_t speed;
        memcpy(&rotor, (const void *)(f->last + 10), 4);
        memcpy(&speed, (const void *)(f->last + 8), 2);
        if (!drive_effort_ok(v, rotor, speed))
            return DRIVE_RANGE;
    }
    return DRIVE_OK;
}
static void prepare_round(void) {
    responding = queued_seq != 0;
    first_tx = 0;
    rejection = 0;
    if (responding) {
        __DMB();
        live = queued;
        queued_seq = 0;
    }
    if (live.count || responding) {
        rejection = validate_plan(&live);
        if (responding && !rejection)
            last_drive = us();
        if (rejection) {
            if (rejection == DRIVE_STALE)
                expiry_count++;
            else
                bad_plans++;
            live.count = 0;
        }
    }
}
static const uint8_t *command_for(int bus, unsigned id) {
    for (unsigned k = 0; k < live.count; k++) {
        const uint8_t *item = live.item[k];
        if (item[0] == ((bus + 1u) << 4 | id)) {
            if (us() - live.accepted_us > MOTION_TTL_US) {
                rejection = DRIVE_STALE;
                live.count = 0;
                expiry_count++;
                return request[id];
            }
            drive_packet(tx_control[bus], item);
            return tx_control[bus];
        }
    }
    return request[id];
}

static uint32_t rd32(const uint8_t *p) {
    uint32_t w;
    memcpy(&w, p, 4);
    return w;
}
/* Read-only cache. Motor task preempts host, so publish one record per
   short critical section. A live flag is valid only during the measured burst. */
unsigned motor_snapshot(uint8_t *data, unsigned page) {
    unsigned skip = page * 4;
    data[0] = 1;
    data[1] = (GPIOB->odt & GPIO_PINS_12) != 0;
    data[2] = abort_now;
    data[3] = 0;
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < 15; i++) {
            volatile Feedback *f = &motor[j][i];
            if (!f->ok)
                continue;
            if (skip) {
                skip--;
                continue;
            }
            if (data[3] >= 4) {
                data[3] |= 0x80;
                return 148;
            }
            uint8_t *p = data + 4 + 36 * data[3]++;
            taskENTER_CRITICAL();
            p[0] = (uint8_t)(j + 1);
            p[1] = i;
            uint32_t ok = f->ok, loss = f->timeout + f->short_rx + f->uart_error + f->crc_error + f->bad_id;
            memcpy(p + 2, &ok, 4);
            memcpy(p + 6, &loss, 4);
            for (int k = 0; k < 26; k++)
                p[10 + k] = f->last[k];
            taskEXIT_CRITICAL();
        }
    return 4 + 36 * data[3];
}
static void stop(uint32_t err) {
    if (!abort_now) {
        abort_now = err;
    }
    power_down();
}
static void close_drive(void) {
    drive_owner = 0;
    if (queued_seq)
        host_drive_reply(queued_seq, DRIVE_ABORTED, queued.accepted_us, 0, NULL, 0, queued.with_imu);
    queued_seq = 0;
    live.count = 0;
}
void motor_quarantine(void) {
    stop(16);
    taskENTER_CRITICAL();
    timer_armed = 0;
    TMR2->iden &= ~TMR_C1_INT;
    taskEXIT_CRITICAL();
    for (unsigned j = 0; j < 3; j++) {
        const Bus *p = &b[j];
        NVIC_DisableIRQ(p->irq);
        NVIC_DisableIRQ(p->drq);
        p->tx->ctrl_bit.chen = 0;
        p->rx->ctrl_bit.chen = 0;
        p->u->ctrl1 = 0;
        p->g->cfgr &= ~(3u << (2 * p->pin));
        p->g->pull &= ~(3u << (2 * p->pin));
        active[j] = 0;
    }
    run.stop_reason = 16;
    run.state = 2;
    close_drive();
}
unsigned motor_state(void) { return run.state == 1 || requested_seconds != 0; }
unsigned motor_request(unsigned seconds, uint32_t owner) {
    if (seconds > 180 && (seconds != STREAM_SESSION || !owner))
        return 1;
    taskENTER_CRITICAL();
    unsigned result = 0;
    if (st.fault & STUCK_MOTOR)
        result = 1;
    else if (!seconds) {
        requested_seconds = 0;
        stop(2);
    } else if (motor_state())
        result = 2;
    else {
        owner_request = owner;
        requested_seconds = seconds;
    }
    taskEXIT_CRITICAL();
    if (seconds && !result)
        xTaskNotifyGive(servo);
    return result;
}
void motor_watchdog(void) {
    if (run.state == 1 && (st.fault & STUCK_MOTOR))
        stop(16);
    if (run.state == 1 && ((int32_t)(us() - until) >= 0 || us() - alive > 30000))
        stop(1);
}
static void setup(int j, int on) {
    const Bus *p = b + j;
    gpio_init_type io;
    gpio_default_para_init(&io);
    io.gpio_pins = 1u << p->pin;
    io.gpio_mode = GPIO_MODE_INPUT;
    if (!on) {
        NVIC_DisableIRQ(p->irq);
        NVIC_DisableIRQ(p->drq);
        p->u->ctrl1 = 0;
        p->tx->ctrl = 0;
        p->rx->ctrl = 0;
        /* Isolation can race another bus's TX ISR. Input mode does not
           require rewriting OMODE, which gpio_init would do. */
        p->g->cfgr &= ~(3u << (2 * p->pin));
        p->g->pull &= ~(3u << (2 * p->pin));
        return;
    }
    usart_reset(p->u);
    usart_init(p->u, 6000000, USART_DATA_8BITS, USART_STOP_1_BIT);
    run.baud_divisor[j] = p->u->baudr;
    if (run.baud_divisor[j] != (j ? 18 : 36)) {
        bus_disabled |= 1u << j;
        p->u->ctrl1 = 0;
        return;
    }
    usart_single_line_halfduplex_select(p->u, TRUE);
    usart_receiver_enable(p->u, TRUE);
    usart_enable(p->u, TRUE);
    gpio_pin_mux_config(p->g, p->pin, p->mux);
    io.gpio_mode = GPIO_MODE_MUX;
    io.gpio_pull = GPIO_PULL_UP;
    io.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    io.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init(p->g, &io);
    dma_init_type d;
    dma_default_para_init(&d);
    d.peripheral_base_addr = (uint32_t)&p->u->dt;
    d.memory_inc_enable = TRUE;
    d.priority = DMA_PRIORITY_HIGH;
    d.memory_base_addr = (uint32_t)rxbuf[j];
    d.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
    dma_init(p->rx, &d);
    dma_interrupt_enable(p->rx, DMA_FDT_INT, TRUE);
    d.direction = DMA_DIR_MEMORY_TO_PERIPHERAL;
    dma_init(p->tx, &d);
    dmamux_init(p->rm, p->req);
    dmamux_init(p->tm, p->req + 1);
    p->dma->clr = p->mask;
    NVIC_SetPriority(p->irq, 2);
    NVIC_SetPriority(p->drq, 6);
    NVIC_ClearPendingIRQ(p->irq);
    NVIC_ClearPendingIRQ(p->drq);
    NVIC_EnableIRQ(p->irq);
    NVIC_EnableIRQ(p->drq);
    usart_dma_receiver_enable(p->u, TRUE);
    usart_dma_transmitter_enable(p->u, TRUE);
}
static void isolate(int j) {
    active[j] = 0;
    bus_disabled |= 1u << j;
    setup(j, 0);
}
/* PA8 and PA9 share OMODE. Priority-2 TX interrupts bypass BASEPRI.
   Mask only the register RMW, including task-side release on errors. */
static inline void set_open_drain(const Bus *p, bool open) {
    uint32_t mask = 1u << p->pin;
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    if (open)
        p->g->omode |= mask;
    else
        p->g->omode &= ~mask;
    __set_PRIMASK(saved);
}
static inline void release(int j) {
    const Bus *p = b + j;
    set_open_drain(p, true);
    p->u->ctrl1 = (1u << 13) | (1u << 2);
    p->tx->ctrl_bit.chen = 0;
    sw[j] = cyc();
    run.tx_remaining[j] = p->tx->dtcnt;
}
void USART1_IRQHandler(void) { release(0); }
void USART2_IRQHandler(void) { release(1); }
void USART3_IRQHandler(void) { release(2); }
static void done(int j) {
    const Bus *p = b + j;
    end[j] = cyc();
    p->rx->ctrl_bit.chen = 0;
    p->dma->clr = p->mask;
    BaseType_t w = pdFALSE;
    if (active[j])
        vTaskNotifyGiveFromISR(servo, &w);
    portYIELD_FROM_ISR(w);
}
void DMA1_Channel3_IRQHandler(void) { done(0); }
void DMA1_Channel5_IRQHandler(void) { done(1); }
void DMA2_Channel1_IRQHandler(void) { done(2); }
static int launch(int j, unsigned id) {
    const Bus *p = b + j;
    if (id >= 15 || abort_now || run.state != 1)
        return 0;
    volatile Feedback *f = &motor[j][id];
    const uint8_t *cmd = command_for(j, id);
    if (rd32(cmd + 16) != s_crc(cmd, 16) || cmd[2] != (0x90 | id) || cmd[0] != 0xfe || cmd[1] != 0xee ||
        cmd[3] != 0) {
        stop(2);
        return 0;
    }
    /* Must first observe a valid idle mark at the master. */
    p->tx->ctrl_bit.chen = 0;
    p->rx->ctrl_bit.chen = 0;
    p->dma->clr = p->mask;
    p->u->ctrl1 = (1u << 13) | (1u << 3);
    (void)p->u->sts;
    (void)p->u->dt;
    p->u->sts = ~USART_TDC_FLAG;
    memset(rxbuf[j], 0, 28);
    p->rx->dtcnt = 26;
    p->tx->dtcnt = 20;
    p->tx->maddr = (uint32_t)cmd;
    active[j] = 1;
    end[j] = sw[j] = 0;
    f->tries++;
    __DMB();
    p->rx->ctrl_bit.chen = 1;
    start[j] = cyc();
    set_open_drain(p, false);
    delay_us(2);
    if (!(p->g->idt & (1u << p->pin))) {
        release(j);
        active[j] = 0;
        run.low_at_tx[j]++;
        return 0;
    }
    /* Never let PendSV defer TDCIE until after the motor reply starts. */
    taskENTER_CRITICAL();
    (void)p->u->sts;
    p->u->sts = ~USART_TDC_FLAG;
    if (!first_tx && (cmd != request[id] || !live.count))
        first_tx = us();
    armed[j] = cyc();
    p->tx->ctrl_bit.chen = 1;
    p->u->ctrl1_bit.tdcien = 1;
    taskEXIT_CRITICAL();
    return 1;
}
/* One outstanding transaction per UART. The next TX on a fast bus does not
 * wait for the slowest peer. Timer channel 1 shares the free-running us clock. */
enum { REPLY_LIMIT_US = 300, RETRY_US = 100000 };
static uint32_t retry_at[3][15];
static uint8_t offline[3][15];
static void check_frame(int j, unsigned id, int scanning) {
    const Bus *p = b + j;
    volatile Feedback *f = &motor[j][id];
    uint32_t flags = p->u->sts;
    active[j] = 0;
    p->rx->ctrl_bit.chen = 0;
    if (!sw[j]) {
        release(j);
        isolate(j);
        return;
    }
    uint8_t *v = rxbuf[j];
    __DMB();
    record(&turn[j], sw[j] - start[j]);
    if (!scanning) {
        record(&dma_turn, sw[j] - armed[j]);
        record(&launch_guard, armed[j] - start[j]);
        if (end[j])
            record(&onwire, end[j] - armed[j]);
    }
    f->nbyte = 26 - p->rx->dtcnt;
    f->sts = flags & 15;
    if (!end[j]) {
        if (f->nbyte)
            f->short_rx++;
        else
            f->timeout++;
    } else if (flags & 15)
        f->uart_error++;
    else if (v[0] != 0xfc || v[1] != 0xee || s_crc(v + 2, 20) != rd32(v + 22))
        f->crc_error++;
    else if ((v[2] & 15) != id)
        f->bad_id++;
    else {
        uint32_t d = end[j] - start[j];
        record(&rtt[j], d);
        if (d > MHZ * 240)
            f->late++;
        uint32_t pos = (v[18] | (v[19] << 8)) & 8191;
        if (!f->ok) {
            f->first_out = f->min_out = f->max_out = pos;
            f->min_v = v[5];
        }
        uint32_t diff = (pos - f->first_out) & 8191;
        if (diff > 4096)
            diff = 8192 - diff;
        if (diff > f->max_step)
            f->max_step = diff;
        if (pos < f->min_out)
            f->min_out = pos;
        if (pos > f->max_out)
            f->max_out = pos;
        if (v[4] > f->high_temp)
            f->high_temp = v[4];
        if (v[5] > f->max_v)
            f->max_v = v[5];
        if (v[5] < f->min_v)
            f->min_v = v[5];
        f->fault |= rd32(v + 14);
        f->warn |= v[19] >> 5;
        if (v[2] & 128)
            f->prot++;
        for (int i = 0; i < 26; i++)
            f->last[i] = v[i];
        f->ok++;
        f->streak = 0;
        offline[j][id] = 0;

        if (!scanning && (v[2] & 0xf0) != 0x10)
            stop(15);
        if (f->fault || f->warn || v[4] >= 55 || (int8_t)v[3] >= 50 || v[5] < 18 || v[5] > 26)
            stop(5);
        return;
    }
    for (int i = 0; i < 26; i++)
        f->bad[i] = v[i];
    if (!scanning) {
        last_loss.count++;
        last_loss.bus = j;
        last_loss.id = id;
        last_loss.round = run.rounds;
        last_loss.status = flags;
        last_loss.rx_size = f->nbyte;
        last_loss.tx_left = run.tx_remaining[j];
        last_loss.prep_cycles = armed[j] - start[j];
        last_loss.turnaround_cycles = sw[j] - armed[j];
        last_loss.duration_cycles = cyc() - armed[j];
        last_loss.rx_finished = end[j];
        last_loss.imu_samples = st.samples;
    }
    if (!scanning && ++f->streak >= 3) {
        offline[j][id] = 1;
        retry_at[j][id] = us() + RETRY_US;
    }
}
volatile struct {
    uint32_t submitted, valid, invalid, skipped, peak_us, last_us;
} bus_diag[3];
void TMR2_GLOBAL_IRQHandler(void) {
    unsigned pending = TMR2->ists & TMR2->iden;
    if (pending & TMR_C2_FLAG)
        host_tx_timer();
    if (!(pending & TMR_C1_FLAG))
        return;
    TMR2->iden &= ~TMR_C1_INT;
    TMR2->ists = ~TMR_C1_FLAG;
    if (timer_armed) {
        BaseType_t w = pdFALSE;
        vTaskNotifyGiveFromISR(servo, &w);
        portYIELD_FROM_ISR(w);
    }
}
static void sleep_to(uint32_t time) {
    taskENTER_CRITICAL();
    TMR2->c1dt = time;
    TMR2->ists = ~TMR_C1_FLAG;
    timer_armed = 1;
    TMR2->iden |= TMR_C1_INT;
    taskEXIT_CRITICAL();
    if ((int32_t)(time - us()) > 0)
        ulTaskNotifyTake(pdTRUE, 1);
    taskENTER_CRITICAL();
    timer_armed = 0;
    TMR2->iden &= ~TMR_C1_INT;
    taskEXIT_CRITICAL();
}

static void publish_round(uint8_t found[3][15], const uint8_t n[3], bool periodic) {
    /* One coherent 100 Hz frame. No stale angle is marked fresh. */
    uint8_t body[6 + 15 * 11] = {0};
    uint32_t now = us();
    memcpy(body, &now, 4);
    body[4] = (GPIOB->odt & GPIO_PINS_12) != 0;
    for (int j = 0; j < 3; j++)
        for (int k = 0; k < n[j]; k++) {
            unsigned id = found[j][k];
            volatile Feedback *f = &motor[j][id];
            uint8_t *p = body + 6 + 11 * body[5]++;
            p[0] = ((j + 1) << 4) | id;
            if (fresh[j] & (1u << id)) {
                p[1] = 1u | ((f->last[2] >> 7) << 1) | ((!!f->fault) << 2) | ((!!f->warn) << 3);
                p[2] = f->last[5];
                p[3] = f->last[18];
                p[4] = f->last[19] & 31;
                for (int i = 0; i < 6; i++)
                    p[5 + i] = f->last[8 + i];
            }
        }
    unsigned size = 6 + body[5] * 11;
    if (responding) {
        for (unsigned i = 0; i < live.count; i++) {
            unsigned address = live.item[i][0];
            if (!(fresh[(address >> 4) - 1] & (1u << (address & 15)))) {
                rejection = DRIVE_MISSING;
                live.count = 0;
                break;
            }
        }
        host_drive_reply(live.seq, abort_now ? DRIVE_ABORTED : rejection, live.accepted_us, first_tx, body,
                         size, live.with_imu);
        responding = false;
    }
    if (periodic && !abort_now)
        host_joints(body, size);
}
static void sweep(uint8_t found[3][15], const uint8_t n[3], unsigned spacing) {
    uint32_t begin = us();
    memset(fresh, 0, sizeof(fresh));
    unsigned next[3] = {0}, id[3] = {0};
    uint32_t deadline[3] = {0};
    unsigned pending = 0;
    for (int j = 0; j < 3; j++)
        if (n[j])
            pending |= 1u << j;
    uint32_t budget = spacing * 1000u - 80;
    while (pending && !abort_now) {
        motor_beat++;
        for (int j = 0; j < 3 && !abort_now; j++) {
            if (!(pending & (1u << j)))
                continue;
            uint32_t now = us();
            if (active[j]) {
                unsigned k = id[j];
                if (!end[j] && (int32_t)(now - deadline[j]) < 0)
                    continue;
                uint32_t old = motor[j][k].ok;
                check_frame(j, k, 0);
                if (motor[j][k].ok == old)
                    bus_diag[j].invalid++;
                else {
                    bus_diag[j].valid++;
                    fresh[j] |= 1u << k;
                }
            }
            if (bus_disabled & (1u << j)) {
                bus_diag[j].skipped += n[j] - next[j];
                next[j] = n[j];
            }
            while (next[j] < n[j]) {
                unsigned k = found[j][next[j]++];
                if (offline[j][k] && (int32_t)(now - retry_at[j][k]) < 0) {
                    bus_diag[j].skipped++;
                    continue;
                }
                if (now - begin >= budget) {
                    bus_diag[j].skipped += n[j] - next[j] + 1;
                    next[j] = n[j];
                    break;
                }
                if (abort_now)
                    break;
                id[j] = k;
                if (!launch(j, k)) {
                    isolate(j);
                    bus_diag[j].skipped += 1 + n[j] - next[j];
                    next[j] = n[j];
                    break;
                }
                deadline[j] = us() + REPLY_LIMIT_US;
                bus_diag[j].submitted++;
                break;
            }
            if (!active[j]) {
                pending &= ~(1u << j);
                uint32_t dur = us() - begin;
                bus_diag[j].last_us = dur;
                if (dur > bus_diag[j].peak_us)
                    bus_diag[j].peak_us = dur;
            }
        }
        if (pending && !abort_now) {
            uint32_t when = begin + 10000;
            for (int j = 0; j < 3; j++)
                if (active[j] && (int32_t)(deadline[j] - when) < 0)
                    when = deadline[j];
            sleep_to(when);
        }
    }
    for (int j = 0; j < 3; j++)
        active[j] = 0;
}

static void scan_group(int ids[3]) {
    int started = 0;
    for (int j = 0; j < 3; j++) {
        if (ids[j] < 0 || (bus_disabled & (1u << j)))
            continue;
        if (!launch(j, ids[j])) {
            isolate(j);
            continue;
        }
        started++;
    }
    if (started)
        delay_us(360);
    for (int j = 0; j < 3; j++)
        if (active[j])
            check_frame(j, ids[j], 1);
    ulTaskNotifyTake(pdTRUE, 0);
}
/* Bring up the transmitter at idle only. Sample the pad before first start bit.
 * A pin that cannot reach high is released and excluded for the entire session. */
static int idle_mark(int j) {
    const Bus *p = b + j;
    uint32_t mask = 1u << p->pin;
    p->u->ctrl1 = (1u << 13) | (1u << 3);
    delay_us(4);
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    p->g->omode &= ~mask;
    __DSB();
    for (volatile unsigned i = 0; i < 8; i++)
        __NOP();
    int high = (p->g->idt & mask) != 0;
    p->g->omode |= mask;
    __set_PRIMASK(saved);
    p->u->ctrl1 = (1u << 13) | (1u << 2);
    run.idle_high[j] = high;
    delay_us(20);
    run.released_high[j] = !!(p->g->idt & mask);
    return high;
}
static void session(unsigned seconds) {
    bool streaming = seconds == STREAM_SESSION;
    const unsigned duration = streaming ? 0u : seconds * 1000000u;
    if (st.fault & STUCK_MOTOR)
        return;
    uint8_t found[3][15], n[3] = {0};
    int ids[3];
    memset((void *)bus_diag, 0, sizeof(bus_diag));
    memset(offline, 0, sizeof(offline));
    bus_disabled = 0;
    memset((void *)&round_cost, 0, sizeof(round_cost));
    memset((void *)&dma_turn, 0, sizeof(dma_turn));
    memset((void *)&onwire, 0, sizeof(onwire));
    memset((void *)&launch_guard, 0, sizeof(launch_guard));
    memset((void *)&last_loss, 0, sizeof(last_loss));

    memset((void *)motor, 0, sizeof(motor));
    memset((void *)&run, 0, sizeof(run));
    memset((void *)rtt, 0, sizeof(rtt));
    memset((void *)turn, 0, sizeof(turn));

    drive_owner = queued_seq = accepted_seq = last_drive = expiry_count = bad_plans = 0;
    live.count = 0;
    responding = false;
    memset(fresh, 0, sizeof(fresh));
    abort_now = 0;
    alive = us();
    until = alive + 8000000 + duration;
    run.state = 1;
    __DMB();
    GPIOB->scr = GPIO_PINS_12;
    const int waits = 320;
    for (int i = 0; i < waits && !abort_now; i++) {
        motor_beat++;
        alive = us();
        vTaskDelay(10);
    }
    for (int j = 0; j < 3; j++)
        setup(j, 1);
    vTaskDelay(3);
    for (int j = 0; j < 3 && !abort_now; j++)
        if (!(bus_disabled & (1u << j)) && !idle_mark(j))
            isolate(j);
    for (int pass = 0; pass < 3 && !abort_now; pass++)
        for (int i = 0; i < 15 && !abort_now; i++) {
            motor_beat++;
            alive = us();
            for (int j = 0; j < 3; j++) {
                ids[j] = run.idle_high[j] ? i : -1;
            }
            scan_group(ids);
            vTaskDelay(2);
        }
    for (int j = 0; j < 3; j++) {
        for (int i = 0; i < 15; i++)
            if (motor[j][i].ok >= 2)
                found[j][n[j]++] = i;
        run.detected[j] = n[j];
    }
    unsigned detected = n[0] + n[1] + n[2];
    if (!detected || detected > 15)
        stop(8);
    run.started_us = us();
    uint32_t finish = run.started_us + duration;
    if (streaming)
        last_drive = run.started_us;
    uint32_t next = run.started_us;
    /* Poll at 100 Hz. A newly queued group can wake this task between ticks.
       Keep the telemetry schedule independent of Linux timing. */
    while (!abort_now && (streaming || (int32_t)(us() - finish) < 0)) {
        uint32_t now = us();
        if (!queued_seq && (int32_t)(now - next) < 0) {
            sleep_to(next);
            continue;
        }
        if ((streaming || last_drive) && now - last_drive > 500000u) {
            stop(17);
            break;
        }
        motor_beat++;
        alive = now;
        if (streaming)
            until = now + 600000u;
        uint32_t round_start = cyc();
        prepare_round();
        sweep(found, n, 10);
        run.rounds++;
        if (!abort_now && !drive_owner)
            drive_owner = owner_request;
        bool periodic = (int32_t)(us() - next) >= 0;
        if (periodic) {
            next += 10000u;
            if ((int32_t)(us() - next) >= 0) {
                run.late_rounds++;
                next = us() + 10000u;
            }
        }
        if (periodic || responding)
            publish_round(found, n, periodic);
        record(&round_cost, cyc() - round_start);
    }
    close_drive();
    run.finished_us = us();
    for (int j = 0; j < 3; j++)
        setup(j, 0);
    power_down();
    run.stop_reason = abort_now;
    run.state = 2;
}
void motor_task(void *p) {
    (void)p;
    servo = xTaskGetCurrentTaskHandle();
    NVIC_SetPriority(TMR2_GLOBAL_IRQn, 6);
    NVIC_EnableIRQ(TMR2_GLOBAL_IRQn);
    crm_periph_clock_enable(CRM_DMA2_PERIPH_CLOCK, TRUE);
    dmamux_enable(DMA2, TRUE);
    crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART2_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART3_PERIPH_CLOCK, TRUE);
    for (;;) {
        motor_beat++;
        if (st.fault & STUCK_MOTOR) {
            power_down();
            vTaskSuspend(NULL);
        }
        unsigned seconds = requested_seconds;
        if (seconds) {
            requested_seconds = 0;
            session(seconds);
        }
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

unsigned motor_diagnostics(uint8_t *out) {
    uint32_t w[12 + 3 * 10] = {1,
                               run.state,
                               abort_now,
                               run.rounds,
                               run.late_rounds,
                               !!drive_owner,
                               live.count,
                               expiry_count,
                               bad_plans,
                               round_cost.peak / MHZ,
                               bus_disabled,
                               !!(GPIOB->odt & GPIO_PINS_12)};
    for (int j = 0; j < 3; j++) {
        uint32_t *q = w + 12 + 10 * j;
        q[0] = run.detected[j];
        q[1] = bus_diag[j].submitted;
        q[2] = bus_diag[j].valid;
        q[3] = bus_diag[j].invalid;
        q[4] = bus_diag[j].skipped;
        q[5] = bus_diag[j].peak_us;
        q[6] = run.idle_high[j];
        q[7] = run.low_at_tx[j];
        for (int id = 0; id < 15; id++) {
            q[8] += motor[j][id].timeout;
            q[9] += motor[j][id].crc_error;
        }
    }
    memcpy(out, w, sizeof(w));
    return sizeof(w);
}
