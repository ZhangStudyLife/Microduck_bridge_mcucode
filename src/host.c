#include "bridge.h"
#include "link.h"
#include "rx.h"
#include "slots.h"
#include "calibration.h"
#include "tilt.h"
static uint32_t reset_reason, reset_at;
static uint8_t rbuf[RX_CAPACITY], rx_batch[RX_CAPACITY], tx[REPLY_LIMIT + 10], reply_buf[LIMIT + 10];
static Link link = {.current = DEFAULT_BAUD};
volatile struct {
    uint32_t baud_divisor, scheduled, completed, dropped, rx_errors, accepted, crc_errors, out_of_order,
        expired, denied, parser_resync, imu_frames, queries, baud, phase, busy_rejects, restarts, rate_hz,
        joint_frames, skipped_joint_frames, rx_overruns;
} uart;
static unsigned waiting;
static uint32_t sample_query;
static uint8_t latest_joints[180];
static volatile unsigned joints_len;
static volatile uint32_t joints_seq;
static uint32_t joints_sent;
static volatile unsigned imu_pending, drive_reply_len;
static uint8_t drive_reply[REPLY_LIMIT + 10];
static volatile unsigned cached_size;
static uint32_t cached_owner;
static unsigned fill_sample(uint8_t data[54]);
/* The motor task writes one receipt after the actual half-duplex exchanges. */
void host_drive_reply(uint32_t seq, unsigned result, uint32_t accepted_us, uint32_t sent_us,
                      const uint8_t *group, unsigned size, unsigned with_imu) {
    uint8_t data[REPLY_LIMIT] = {0};
    if (drive_reply_len || size > LIMIT - 9)
        return;
    data[0] = result;
    memcpy(data + 1, &accepted_us, 4);
    memcpy(data + 5, &sent_us, 4);
    if (size)
        memcpy(data + 9, group, size);
    if (with_imu && !result) {
        fill_sample(data + 9 + size);
        size += 54;
    }
    unsigned n = pack(drive_reply, with_imu ? 0x43 : 0x41, seq, data, 9 + size);
    __DMB();
    cached_size = n;
    drive_reply_len = n;
    xTaskNotifyGive(host);
}
/* One writer (motor), one lower-priority reader (host). Never wait for serial. */
void host_joints(const uint8_t *data, unsigned length) {
    if (length > sizeof(latest_joints) || uart.baud < 1000000)
        return;
    memcpy(latest_joints, data, length);
    joints_len = length;
    __DMB();
    joints_seq++;
    xTaskNotifyGive(host);
}
static uint32_t tx_time;
/* Space bursts for hosts with a 64-byte PIO FIFO. No delay loops in tasks or ISRs.
   TMR2 CH1 is the motor timer; CH2 paces UART4 exclusively. */
static volatile uint32_t tx_end_us;
static volatile unsigned tx_len, tx_offset;
static volatile unsigned gap_us = 140;
static void send_part(void) {
    unsigned count = tx_len - tx_offset;
    if (gap_us && uart.baud >= 1000000 && count > 52)
        count = 52;
    DMA2_CHANNEL3->ctrl_bit.chen = 0;
    DMA2->clr = 0xf00;
    DMA2_CHANNEL3->maddr = (uint32_t)(tx + tx_offset);
    DMA2_CHANNEL3->dtcnt = count;
    tx_offset += count;
    USART4->sts = ~USART_TDC_FLAG;
    __DMB();
    DMA2_CHANNEL3->ctrl_bit.chen = 1;
    USART4->ctrl1_bit.tdcien = 1;
}
void host_tx_timer(void) {
    TMR2->iden &= ~TMR_C2_INT;
    TMR2->ists = ~TMR_C2_FLAG;
    if (tx_len && tx_offset < tx_len)
        send_part();
}
static void next_part(void) {
    uint32_t due = tx_end_us + gap_us;
    if (uart.baud >= 1000000 && gap_us && (int32_t)(due - us()) > 8) {
        TMR2->c2dt = due;
        TMR2->ists = ~TMR_C2_FLAG;
        TMR2->iden |= TMR_C2_INT;
        if ((int32_t)(due - us()) <= 0)
            host_tx_timer();
    } else
        send_part();
}
static int transmitting(void) { return tx_len != 0; }
static RxPosition consumer;
static volatile uint32_t rx_wraps, rx_gaps;
static Parser parser;

/* DMA2 status bits only. The SDK's DMA2 flag constants include a bank tag. */
enum { RX_FULL = 0x2000u, RX_HALF = 0x4000u, RX_EVENTS = RX_FULL | RX_HALF };
void DMA2_Channel4_IRQHandler(void) {
    unsigned pending = DMA2->sts & RX_EVENTS;
    if (!pending)
        return;
    DMA2->clr = pending;
    /* Both flags latched: a long interrupt stall may have hidden whole laps. */
    if (pending == RX_EVENTS)
        rx_gaps++;
    if (pending & RX_FULL)
        rx_wraps++;
    BaseType_t w = pdFALSE;
    vTaskNotifyGiveFromISR(host, &w);
    portYIELD_FROM_ISR(w);
}
static int rx_snapshot(RxPosition *p) {
    __DMB();
    uint32_t wraps = rx_wraps;
    uint32_t gaps = rx_gaps;
    uint32_t left = DMA2_CHANNEL4->dtcnt;
    /* Defer on a reload or an IRQ crossing the sample. Never spin on DMA. */
    if (!left || left > RX_CAPACITY || (DMA2->sts & RX_EVENTS) || wraps != rx_wraps)
        return 0;
    p->bytes = wraps * RX_CAPACITY + RX_CAPACITY - left;
    p->gaps = gaps;
    __DMB();
    return 1;
}

volatile Stat cost_tx, cost_rx, wire_time;
static volatile uint32_t tx_start;
static void configure_baud(uint32_t rate) {
    NVIC_DisableIRQ(USART4_IRQn);
    NVIC_DisableIRQ(DMA2_Channel4_IRQn);
    taskENTER_CRITICAL();
    TMR2->iden &= ~TMR_C2_INT;
    tx_len = tx_offset = 0;
    taskEXIT_CRITICAL();
    crm_periph_clock_enable(CRM_USART4_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA2_PERIPH_CLOCK, TRUE);
    dmamux_enable(DMA2, TRUE);
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    /* Reset only the host UART and its own DMA pair. Other channels drive the servo buses. */
    usart_reset(USART4);
    dma_reset(DMA2_CHANNEL3);
    dma_reset(DMA2_CHANNEL4);
    DMA2->clr = 0xff00;
    consumer = (RxPosition){0};
    rx_wraps = rx_gaps = 0;
    parser.used = waiting = imu_pending = sample_query = 0;
    joints_sent = joints_seq;
    usart_init(USART4, rate, USART_DATA_8BITS, USART_STOP_1_BIT);
    uart.baud_divisor = USART4->baudr;
    uart.baud = rate;
    dma_init_type d;
    dma_default_para_init(&d);
    d.peripheral_base_addr = (uint32_t)&USART4->dt;
    d.memory_inc_enable = TRUE;
    d.priority = DMA_PRIORITY_MEDIUM;
    d.direction = DMA_DIR_MEMORY_TO_PERIPHERAL;
    d.memory_base_addr = (uint32_t)tx;
    dma_init(DMA2_CHANNEL3, &d);
    d.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
    d.memory_base_addr = (uint32_t)rbuf;
    d.loop_mode_enable = TRUE;
    d.buffer_size = sizeof(rbuf);
    dma_init(DMA2_CHANNEL4, &d);
    dma_interrupt_enable(DMA2_CHANNEL4, DMA_HDT_INT | DMA_FDT_INT, TRUE);
    dmamux_init(DMA2MUX_CHANNEL3, DMAMUX_DMAREQ_ID_USART4_TX);
    dmamux_init(DMA2MUX_CHANNEL4, DMAMUX_DMAREQ_ID_USART4_RX);
    NVIC_SetPriority(DMA2_Channel4_IRQn, 6);
    NVIC_ClearPendingIRQ(DMA2_Channel4_IRQn);
    NVIC_EnableIRQ(DMA2_Channel4_IRQn);
    DMA2_CHANNEL4->ctrl_bit.chen = 1;
    usart_dma_receiver_enable(USART4, TRUE);
    usart_dma_transmitter_enable(USART4, TRUE);
    usart_receiver_enable(USART4, TRUE);
    usart_transmitter_enable(USART4, TRUE);
    usart_enable(USART4, TRUE);
    USART4->ctrl1_bit.idleien = 1;
    NVIC_SetPriority(USART4_IRQn, 6);
    NVIC_ClearPendingIRQ(USART4_IRQn);
    NVIC_EnableIRQ(USART4_IRQn);
}
static void init_pins(void) {
    /* Avoid GPIOA OMODE read-modify-writes during in-session UART recovery. */
    /* J1 RX=PA1, TX=PA0. */
    gpio_init_type pins;
    gpio_default_para_init(&pins);
    pins.gpio_pins = GPIO_PINS_0 | GPIO_PINS_1;
    pins.gpio_mode = GPIO_MODE_MUX;
    pins.gpio_pull = GPIO_PULL_UP;
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE0, GPIO_MUX_8);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE1, GPIO_MUX_8);
    gpio_init(GPIOA, &pins);
}
void USART4_IRQHandler(void) {
    BaseType_t wake_host = pdFALSE;
    uint32_t flags = USART4->sts;
    if (flags & USART_IDLEF_FLAG) {
        (void)USART4->dt;
        if (flags & 15)
            uart.rx_errors++;
    }
    if ((flags & USART_TDC_FLAG) && USART4->ctrl1_bit.tdcien) {
        USART4->ctrl1_bit.tdcien = 0;
        tx_end_us = us();
        if (tx_offset < tx_len) {
            next_part();
            if (!(flags & USART_IDLEF_FLAG))
                return;
        } else {
            tx_len = 0;
            record(&wire_time, cyc() - tx_start);
            uart.completed++;
        }
    }
    vTaskNotifyGiveFromISR(host, &wake_host);
    portYIELD_FROM_ISR(wake_host);
}
static int uart_failed(void) {
    /* Cable silence is normal. A disabled RX channel is not: without this check
     * a still-running task could keep feeding the watchdog with no recovery path. */
    return !DMA2_CHANNEL4->ctrl_bit.chen || (DMA2->sts & 0x8800u) || !USART4->ctrl1_bit.uen ||
           !USART4->ctrl1_bit.ren || !USART4->ctrl1_bit.ten || !USART4->ctrl3_bit.dmaren ||
           !USART4->ctrl3_bit.dmaten || (transmitting() && us() - tx_time > 30000u);
}
static void schedule(const uint8_t *p, unsigned n) {
    if (transmitting() || !n || n > sizeof(tx)) {
        uart.dropped++;
        return;
    }
    if (p != tx)
        memcpy(tx, p, n);
    tx_time = us();
    tx_start = cyc();
    taskENTER_CRITICAL();
    tx_len = n;
    tx_offset = 0;
    next_part();
    taskEXIT_CRITICAL();
    uart.scheduled++;
}
void host_send(void) {
    imu_pending = 1;
    if (host)
        xTaskNotifyGive(host);
}
static void request_reset(uint32_t reason) {
    motor_request(0, 0);
    reset_at = us() + 30000;
    reset_reason = reason;
}
static void control_request(void) {
    uint32_t seq, token;
    memcpy(&seq, parser.buf + 4, 4);
    memcpy(&token, parser.buf + 16, 4);
    uint8_t op = parser.buf[12], arg = parser.buf[13];
    unsigned result = 0;
    const Header *current = (const Header *)(APP_SLOT == SLOT_A ? META_A : META_B);
    int trial = current->confirmed != 0xc011f18au;
    if (!seq || !token || token != link.hello_seq || us() - link.hello_time > 500000 || parser.buf[14] ||
        parser.buf[15] || link.phase != LINK_STABLE)
        result = 3;
    else {
        link.hello_seq = 0;
        switch (op) {
        case 0:
            break;
        case 1:
            if (arg == 50 || arg == 100)
                publish_hz = arg;
            else
                result = 1;
            break;
        case 2:
            request_reset(MAIL_RESET);
            break;
        case 3:
            if (motor_state() || (GPIOB->odt & GPIO_PINS_12))
                result = 2;
            else
                request_reset(MAIL_UPDATE);
            break;
        case 4:
            result = imu_request(6);
            break;
        case 5:
            result = imu_request(arg);
            break;
        case 6:
            result = trial && arg ? 2 : motor_request(arg, 0);
            break;
        /* A status read or unrelated heartbeat cannot confirm a trial. */
        case 7:
            if (!trial || st.fault || arg > 1 || st.ticks < 1250 || !uart.completed ||
                (!arg && (!st.valid || st.samples < 1000)))
                result = 2;
            else
                request_reset(MAIL_CONFIRM);
            break;
        case 8:
            /* Flash erase is maintenance, never run while driving servos or fitting a pose. */
            if (trial || motor_state() || (GPIOB->odt & GPIO_PINS_12) || calibration_op || !st.calibrated ||
                (cal_status.state >= CAL_READY && cal_status.state <= CAL_SOLVING))
                result = 2;
            else if (!Cal_Save())
                result = 4;
            break;
        case 11:
            if (arg > 50 || motor_state())
                result = 2;
            else
                gap_us = arg * 10u;
            break;
        case 10:
            result = (trial || link.current < 1000000 || !arg) ? 2 : motor_request(arg, seq);
            break;
        case 9:
            if (arg > 1)
                result = 1;
            else
                tilt_adaptive = arg;
            break;
        default:
            result = 1;
        }
    }
    uint32_t state[] = {BOARD,
                        op,
                        result,
                        publish_hz,
                        st.samples,
                        st.missed,
                        st.overruns,
                        st.dma_err,
                        st.stalls,
                        st.health,
                        st.valid,
                        st.calibrated,
                        st.fault,
                        us(),
                        st.busy_permil,
                        st.period_min,
                        st.period_max,
                        total.peak,
                        compute.peak,
                        uart.dropped,
                        uart.rx_errors,
                        uart.crc_errors,
                        uart.restarts,
                        motor_state(),
                        bus_disabled,
                        cal_status.state,
                        cal_status.poses,
                        cal_status.error,
                        st.clock,
                        st.clock_source,
                        st.stack_imu,
                        st.stack_servo,
                        st.stack_host,
                        tilt_adaptive};
    waiting = pack(reply_buf, 0x39, seq, state, sizeof(state));
}
/* Read-only IMU and current image diagnostics. */
static void read_info(void) {
    uint32_t seq;
    memcpy(&seq, parser.buf + 4, 4);
    uint8_t op = parser.buf[8], payload[134] = {op, 0};
    uint32_t flags =
        st.valid | (st.calibrated << 1) | ((cal_params.flags & 2) << 1) | ((st.health != 0) << 5);
    unsigned n = 2;
    if (op == 1) {
        uint32_t words[] = {1,
                            link.current,
                            publish_hz,
                            10,
                            flags,
                            st.samples,
                            st.sample_us,
                            st.ticks,
                            st.id,
                            st.boot == 3 ? 6 : st.boot,
                            st.health,
                            st.missed,
                            0,
                            st.stalls,
                            st.clip,
                            0,
                            st.dma_err,
                            st.overruns,
                            uart.dropped,
                            uart.restarts,
                            uart.rx_errors,
                            uart.crc_errors,
                            cal_status.mode,
                            cal_status.state,
                            cal_status.poses,
                            cal_status.samples,
                            cal_status.stable,
                            cal_status.total_samples,
                            cal_status.error,
                            cal_status.solve_steps,
                            0};
        memcpy(payload + n, words, sizeof(words));
        n += sizeof(words);
        memcpy(payload + n, &cal_status.fit_rms, 4);
        memcpy(payload + n + 4, &cal_status.max_norm_error, 4);
        n += 8;
        uart.queries++;
    } else if (op == 8) {
        uint32_t words[] = {1,
                            st.fault,
                            st.clock,
                            st.boot == 3 ? 6 : st.boot,
                            st.health,
                            st.id,
                            st.edges,
                            0,
                            0,
                            GPIOB->idt & 1,
                            st.samples ? us() - st.sample_us : 0xffffffffu,
                            flags,
                            0,
                            st.samples};
        memcpy(payload + n, words, sizeof(words));
        n += sizeof(words);
    } else if (op == 9) {
        CalParams cal = cal_params;
        for (unsigned i = 0; i < 3; i++)
            cal.gyro_bias[i] = st.bias[i];
        cal.flags = (cal.flags & 2) | st.calibrated;
        memcpy(payload + n, &cal, sizeof(cal));
        n += sizeof(cal);
    } else if (op == 10) {
        /* Boot already checked the image. Never scan 56 KiB in the serial task. */
        const Header *h = (const Header *)(APP_SLOT == SLOT_A ? META_A : META_B);
        uint32_t image[] = {h->board, h->addr, h->size, h->crc, h->generation, h->confirmed};
        memcpy(payload + n, image, sizeof(image));
        n += sizeof(image);
    } else if (op == 11) {
        uint32_t diag[] = {1, uart.rx_overruns, st.stack_control, st.stack_idle, st.stack_msp};
        _Static_assert(2 + sizeof(diag) + sizeof(previous_fault) <= sizeof(payload), "diagnostic size");
        memcpy(payload + n, diag, sizeof(diag));
        n += sizeof(diag);
        memcpy(payload + n, &previous_fault, sizeof(previous_fault));
        n += sizeof(previous_fault);
    } else
        payload[1] = 1;
    waiting = pack(reply_buf, 0x11, seq, payload, n);
}
static void ingest(uint8_t c) {
    int op = parse(&parser, c, us());
    if (!op)
        return;
    if (waiting || sample_query || link.phase == LINK_GUARD || link.phase == LINK_DRAIN) {
        uart.busy_rejects++;
        return;
    }
    if (reset_reason)
        return;
    if (op == LINK_DRIVE || op == LINK_BUS_INFO) {
        if (link.phase != LINK_STABLE)
            return;
        uint32_t seq;
        memcpy(&seq, parser.buf + 4, 4);
        if (op == LINK_BUS_INFO) {
            uint8_t data[LIMIT];
            unsigned n = motor_diagnostics(data);
            waiting = pack(reply_buf, 0x3d, seq, data, n);
        } else if (parser.buf[2] == 0x44) {
            /* Read-only replay. Never requeue or extend the life of a motor command. */
            uint32_t owner;
            memcpy(&owner, parser.buf + 12, 4);
            taskENTER_CRITICAL();
            uint32_t saved = 0, stamp = 0;
            memcpy(&saved, drive_reply + 4, 4);
            memcpy(&stamp, drive_reply + 9, 4);
            if (!drive_reply_len && owner && owner == cached_owner && saved == seq && cached_size &&
                us() - stamp < MOTION_TTL_US && motor_state())
                drive_reply_len = cached_size;
            taskEXIT_CRITICAL();
        } else if (!drive_reply_len) {
            uint32_t received = us();
            unsigned rc = motor_submit(parser.buf + 8, parser.buf[3], seq, received, parser.buf[2] == 0x42);
            if (!rc)
                memcpy(&cached_owner, parser.buf + 12, 4);
            if (rc) {
                uint8_t data[9] = {rc};
                memcpy(data + 1, &received, 4);
                waiting = pack(reply_buf, parser.buf[2] + 1, seq, data, sizeof(data));
            }
        }
        return;
    }
    if (op == LINK_LEGACY) {
        if (link.phase == LINK_STABLE)
            read_info();
        return;
    }
    if (op == LINK_SAMPLE) {
        if (link.phase == LINK_STABLE)
            memcpy(&sample_query, parser.buf + 4, 4);
        return;
    }
    if (op == LINK_CONTROL) {
        control_request();
        return;
    }
    if (op >= LINK_HELLO) {
        uint32_t slot = 0, generation = 0, confirmed = 0;
        slot = APP_SLOT;
        const Header *h = (const Header *)(APP_SLOT == SLOT_A ? META_A : META_B);
        generation = h->generation;
        confirmed = h->confirmed;
        unsigned health = st.valid | ((!!(GPIOB->odt & GPIO_PINS_12)) << 1) | ((!!st.fault) << 2) |
                          ((st.health & 255) << 8) | (bus_disabled << 16);
        waiting = link_frame(&link, &parser, op, us(), (health & 2) || motor_state(), health, slot,
                             generation, confirmed, reply_buf);
        return;
    }
    if (link.phase != LINK_STABLE)
        return;
    if (op == 3) {
        if (!(GPIOB->odt & GPIO_PINS_12) && !(GPIOB->idt & GPIO_PINS_12))
            request_reset(MAIL_UPDATE);
        return;
    }
    uart.queries++;
    if (op == 2) {
        uint8_t body[148];
        unsigned len = motor_snapshot(body, parser.buf[10]);
        waiting = pack(reply_buf, 0x33, parser.last, body, len);
        return;
    }
    uint32_t state[8] = {parser.last, us(), st.valid, st.samples, st.fault, 0, 0, 0};
    const Header *h = (const Header *)(APP_SLOT == SLOT_A ? META_A : META_B);
    state[5] = APP_SLOT;
    state[6] = h->generation;
    state[7] = h->confirmed;
    waiting = pack(reply_buf, 0x31, parser.last, state, sizeof(state));
}
/* A higher-priority sensor task publishes the counter last. Build the response
 * only when TX is idle so a previous frame never ages a snapshot in the queue. */
static unsigned fill_sample(uint8_t data[54]) {
    uint32_t seq, stamp;
    float q[4], g[3], a[3];
    uint8_t valid;
    do {
        seq = st.samples;
        stamp = st.sample_us;
        valid = st.valid | (st.calibrated << 1) | ((cal_params.flags & 2) << 1);
        for (int i = 0; i < 4; i++)
            q[i] = st.q[i];
        for (int i = 0; i < 3; i++) {
            g[i] = st.g[i];
            a[i] = st.a[i];
        }
    } while (seq != st.samples);
    uint32_t age = us() - stamp;
    if (age > 2500)
        valid &= ~1u;
    encode_imu(data, stamp, valid, q, g, a);
    memcpy(data + 46, &seq, 4);
    memcpy(data + 50, &age, 4);
    return valid & 1u;
}
static unsigned sample_packet(uint8_t *out, uint32_t query) {
    uint8_t data[54];
    unsigned valid = fill_sample(data);
    if (query)
        return pack(out, 0x3b, query, data, sizeof(data));
    if (!valid)
        return 0;
    return pack(out, 1, ++uart.imu_frames, data, 46);
}
void host_task(void *p) {
    (void)p;
    host = xTaskGetCurrentTaskHandle();
    vTaskDelay(50);
    configure_baud(link.current);
    init_pins();

    for (;;) {
        ulTaskNotifyTake(pdTRUE, 1);
        uint32_t began = cyc();
        host_beat++;
        if (reset_reason && ((!waiting && !transmitting()) || (int32_t)(us() - reset_at) >= 0))
            reboot(reset_reason);
        if (uart_failed()) {
            uart.restarts++;
            uint32_t stable = link.phase == LINK_TRIAL ? link.old : link.current;
            link = (Link){.current = stable};
            configure_baud(stable);
        }
        uint32_t rate = link_poll(&link, us(), !waiting && !transmitting());
        if (rate)
            configure_baud(rate);
        uart.phase = link.phase;
        if (USART4->sts & 15) {
            uart.rx_errors++;
            (void)USART4->dt;
            parser.used = 0;
        }
        int received = rx_take(&consumer, rbuf, rx_batch, rx_snapshot);
        if (received < 0) {
            uart.rx_overruns++;
            uart.rx_errors++;
            parser.used = 0;
        }
        for (int i = 0; i < received; i++)
            ingest(rx_batch[i]);
        record(&cost_rx, cyc() - began);
        uart.accepted = parser.good;
        uart.crc_errors = parser.crc;
        uart.out_of_order = parser.seq;
        uart.expired = parser.expired;
        uart.denied = parser.denied;
        uart.parser_resync = parser.resync;
        uart.rate_hz = publish_hz;

        if (transmitting())
            continue;
        if (drive_reply_len) {
            __DMB();
            schedule(drive_reply, drive_reply_len);
            drive_reply_len = 0;
            continue;
        }
        if (waiting) {
            schedule(reply_buf, waiting);
            waiting = 0;
            continue;
        }
        if (link.phase != LINK_STABLE || reset_reason)
            continue;
        if (sample_query) {
            unsigned n = sample_packet(reply_buf, sample_query);
            sample_query = 0;
            schedule(reply_buf, n);
            continue;
        }
        uint32_t joint_id = joints_seq;
        if (joint_id != joints_sent) {
            __DMB();
            unsigned n = pack(tx, 0x34, joint_id, latest_joints, joints_len);
            __DMB();
            if (joint_id == joints_seq && n) {
                schedule(tx, n);
                uart.skipped_joint_frames += joint_id - joints_sent - 1;
                uart.joint_frames++;
                joints_sent = joint_id;
            }
            continue;
        }
        if (!imu_pending)
            continue;
        imu_pending = 0;
        began = cyc();
        unsigned len = sample_packet(tx, 0);
        if (len)
            schedule(tx, len);
        record(&cost_tx, cyc() - began);
    }
}
