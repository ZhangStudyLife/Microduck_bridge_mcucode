#include "bridge.h"
#include "calibration.h"
#include "tilt.h"
#define CS_H() (GPIOA->scr = GPIO_PINS_4)
#define CS_L() (GPIOA->clr = GPIO_PINS_4)
static volatile unsigned imu_error;
static uint8_t byte(uint8_t v) {
    uint32_t start = cyc();
    SPI1->dt = v;
    while (!(SPI1->sts & SPI_I2S_RDBF_FLAG))
        if (cyc() - start > 21600) {
            imu_error = 10;
            return 0;
        }
    return SPI1->dt;
}
static uint8_t reg(uint8_t a, uint8_t v) {
    CS_L();
    byte(a);
    uint8_t r = byte(v);
    CS_H();
    return r;
}
static volatile uint8_t rx[17];
static uint8_t tx[17] = {0x9e};
static volatile uint32_t edge, stamp, dma_done, busy;
static void quiesce(void) {
    NVIC_DisableIRQ(EXINT0_IRQn);
    NVIC_DisableIRQ(DMA1_Channel1_IRQn);
    DMA1_CHANNEL1->ctrl_bit.chen = 0;
    DMA1_CHANNEL2->ctrl_bit.chen = 0;
    DMA1->clr = DMA1_GL1_FLAG | DMA1_GL2_FLAG;
    NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
    NVIC_ClearPendingIRQ(EXINT0_IRQn);
    CS_H();
    busy = 0;
    st.valid = 0;
    st.boot = 2;
    ulTaskNotifyTake(pdTRUE, 0);
}
/* gpio_init writes the entire OMODE register. Configure fixed pins once,
   before any servo transmission, also when the IMU needs repeated resets. */
static void init_pins(void) {
    gpio_init_type gpio;
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    gpio_default_para_init(&gpio);
    CS_H();
    gpio.gpio_pins = GPIO_PINS_4;
    gpio.gpio_mode = GPIO_MODE_OUTPUT;
    gpio.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init(GPIOA, &gpio);
    gpio.gpio_pins = GPIO_PINS_5 | GPIO_PINS_6 | GPIO_PINS_7;
    gpio.gpio_mode = GPIO_MODE_MUX;
    gpio_init(GPIOA, &gpio);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE5, GPIO_MUX_5);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE6, GPIO_MUX_5);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE7, GPIO_MUX_5);
    gpio.gpio_pins = GPIO_PINS_0;
    gpio.gpio_mode = GPIO_MODE_INPUT;
    gpio.gpio_pull = GPIO_PULL_DOWN;
    gpio_init(GPIOB, &gpio);
}
static void init(void) {
    spi_init_type spi;
    dma_init_type dma;
    exint_init_type ext;
    crm_periph_clock_enable(CRM_SPI1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);
    quiesce();
    spi_i2s_reset(SPI1);
    dma_reset(DMA1_CHANNEL1);
    dma_reset(DMA1_CHANNEL2);
    imu_error = 0;
    spi_default_para_init(&spi);
    spi.master_slave_mode = SPI_MODE_MASTER;
    spi.mclk_freq_division = SPI_MCLK_DIV_32;
    spi.clock_polarity = SPI_CLOCK_POLARITY_HIGH;
    spi.clock_phase = SPI_CLOCK_PHASE_2EDGE;
    spi.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
    spi_init(SPI1, &spi);
    spi_enable(SPI1, TRUE);
    vTaskDelay(12);
    st.id = reg(0x8f, 0);
    if (st.id != 0x70) {
        if (!imu_error)
            imu_error = 11;
        return;
    }
    /* ST reset sequence: power down both sensing chains and poll SW_RESET. */
    reg(0x10, 0);
    reg(0x11, 0);
    reg(0x12, 1);
    for (unsigned i = 0; i < 5; i++) {
        vTaskDelay(1);
        if (!(reg(0x92, 0) & 1))
            break;
        if (i == 4 || imu_error) {
            imu_error = 18;
            return;
        }
    }
    /* HA01 ODR=1 kHz, 2000 dps, 16 g, block data update, gyro DRDY on INT1. */
    const uint8_t cfg[][2] = {{0x12, 0x44}, {0x10, 0x10}, {0x11, 0x10}, {0x62, 1}, {0x15, 4},
                              {0x17, 3},    {0x11, 0x19}, {0x10, 0x19}, {0x0d, 2}};
    for (unsigned i = 0; i < sizeof(cfg) / 2; i++) {
        reg(cfg[i][0], cfg[i][1]);
        vTaskDelay(2);
        uint8_t v = reg(cfg[i][0] | 128, 0);
        if (v != cfg[i][1]) {
            st.bad_config = (cfg[i][0] << 8) | v;
            if (!imu_error)
                imu_error = 12;
            return;
        }
    }
    dmamux_enable(DMA1, TRUE);
    dma_default_para_init(&dma);
    dma.memory_base_addr = (uint32_t)rx;
    dma.peripheral_base_addr = (uint32_t)&SPI1->dt;
    dma.memory_inc_enable = TRUE;
    dma.priority = DMA_PRIORITY_VERY_HIGH;
    dma.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
    dma_init(DMA1_CHANNEL1, &dma);
    dma.memory_base_addr = (uint32_t)tx;
    dma.direction = DMA_DIR_MEMORY_TO_PERIPHERAL;
    dma_init(DMA1_CHANNEL2, &dma);
    dmamux_init(DMA1MUX_CHANNEL1, DMAMUX_DMAREQ_ID_SPI1_RX);
    dmamux_init(DMA1MUX_CHANNEL2, DMAMUX_DMAREQ_ID_SPI1_TX);
    dma_interrupt_enable(DMA1_CHANNEL1, DMA_FDT_INT | DMA_DTERR_INT, TRUE);
    vTaskDelay(40); /* gyro turn-on is 30 ms */
    scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOB, SCFG_PINS_SOURCE0);
    exint_default_para_init(&ext);
    ext.line_select = EXINT_LINE_0;
    ext.line_enable = TRUE;
    ext.line_mode = EXINT_LINE_INTERRUPUT;
    ext.line_polarity = EXINT_TRIGGER_RISING_EDGE;
    exint_init(&ext);
    exint_flag_clear(EXINT_LINE_0);
    NVIC_SetPriority(EXINT0_IRQn, 4);
    NVIC_SetPriority(DMA1_Channel1_IRQn, 5);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    /* Release any latched DRDY before enabling EXINT. */
    CS_L();
    byte(0xa0);
    for (int i = 0; i < 14; i++)
        byte(0);
    CS_H();
    spi_i2s_dma_receiver_enable(SPI1, TRUE);
    spi_i2s_dma_transmitter_enable(SPI1, TRUE);
    if (imu_error)
        return;
    st.boot = 3;
    NVIC_EnableIRQ(EXINT0_IRQn);
}
void EXINT0_IRQHandler(void) {
    uint32_t t = cyc(), u = us();
    EXINT->intsts = EXINT_LINE_0;
    st.edges++;
    if (imu_error || busy) {
        if (imu_error)
            NVIC_DisableIRQ(EXINT0_IRQn);
        st.overruns++;
        return;
    }
    busy = 1;
    edge = t;
    stamp = u;
    DMA1->clr = DMA1_GL1_FLAG | DMA1_GL2_FLAG;
    DMA1_CHANNEL1->dtcnt = sizeof(rx);
    DMA1_CHANNEL2->dtcnt = sizeof(tx);
    CS_L();
    __DMB();
    DMA1_CHANNEL1->ctrl_bit.chen = 1;
    DMA1_CHANNEL2->ctrl_bit.chen = 1;
}
void DMA1_Channel1_IRQHandler(void) {
    uint32_t flags = DMA1->sts;
    DMA1_CHANNEL1->ctrl_bit.chen = 0;
    DMA1_CHANNEL2->ctrl_bit.chen = 0;
    DMA1->clr = DMA1_GL1_FLAG | DMA1_GL2_FLAG;
    CS_H();
    dma_done = cyc();
    if (!(flags & DMA1_FDT1_FLAG) || (flags & DMA1_DTERR1_FLAG)) {
        st.dma_err++;
        imu_error = 13;
    }
    BaseType_t w = pdFALSE;
    vTaskNotifyGiveFromISR(sensor, &w);
    portYIELD_FROM_ISR(w);
}
volatile uint32_t calibration_op;
unsigned imu_request(unsigned op) {
    if (op < 1 || op > 6)
        return 1;
    if (op != 6 && calibration_op)
        return 2;
    if ((st.fault & STUCK_IMU) || (op != 6 && st.health))
        return 2;
    calibration_op = op;
    return 0;
}
void sensor_task(void *arg) {
    (void)arg;
    sensor = xTaskGetCurrentTaskHandle();
    init_pins();
    Tilt_Reset();
    Cal_Init();
    Cal_Load();
    st.calibrated = cal_params.flags & 1;
    for (unsigned i = 0; i < 3; i++)
        st.bias[i] = cal_params.gyro_bias[i];
    uint32_t last = 0;
    unsigned bad_frames = 0, warmup = 0;
    uint32_t due = 0;
    init();
    for (;;) {
        imu_beat++;
        if (calibration_op == 6) {
            imu_error = 17;
            calibration_op = 0;
        }
        if (st.fault & STUCK_IMU) {
            quiesce();
            vTaskSuspend(NULL);
        }
        if (imu_error) {
            st.health = imu_error;
            quiesce();
            if (calibration_op != 6)
                calibration_op = 0;
            Tilt_RestartCalibration();
            Cal_Pause();
            last = 0;
            warmup = 0;
            due = 0;
            bad_frames = 0;
            Tilt_Reset();
            vTaskDelay(20);
            imu_beat++;
            init();
            continue;
        }
        if (!ulTaskNotifyTake(pdTRUE, 10)) {
            st.stalls++;
            imu_error = 14;
            continue;
        }
        if (imu_error)
            continue;
        uint32_t now = cyc(), t = edge, u = stamp, d = dma_done, delta = u - last;
        if (imu_error)
            continue;
        int16_t raw[7];
        for (int i = 0; i < 7; i++)
            raw[i] = (int16_t)(rx[3 + 2 * i] | (rx[4 + 2 * i] << 8));
        uint8_t flags = rx[1];

        busy = 0;
        /* Bit 6 is reserved. A disconnected MISO stuck high must not look like DRDY. */
        if ((flags & 0x43u) != 3) {
            Tilt_RestartCalibration();
            Cal_Pause();
            st.valid = 0;
            if (++bad_frames >= 3)
                imu_error = 15;
            continue;
        }
        bad_frames = 0;
        st.health = 0;
        if (last) {
            if (!st.period_min || delta < st.period_min)
                st.period_min = delta;
            if (delta > st.period_max)
                st.period_max = delta;
            if (delta > 1500) {
                Tilt_RestartCalibration();
                Cal_Pause();
                st.missed += (delta + 500) / 1000 - 1;
                st.valid = 0;
                if (delta >= 10000) {
                    Tilt_Reset();
                    warmup = 0;
                    due = 0;
                }
            }

        } else
            delta = 1000;
        last = u;
        float g[3], a[3], q[4] = {1, 0, 0, 0};
        for (int i = 0; i < 3; i++) {
            g[i] = raw[1 + i] * .070f;
            a[i] = raw[4 + i] * .000488f;
            if (fabsf(g[i]) > 1930 || fabsf(a[i]) > 15.5f)
                st.clip++;
        }
        if (flags & 4)
            st.temp = 25 + raw[0] * (1.f / 256);
        uint32_t seq = st.samples + 1;
        unsigned op = calibration_op;
        if (op && op != 6) {
            unsigned result = 0;
            switch (op) {
            case 1:
                result = Cal_StartAccel();
                break;
            case 2:
                result = Cal_Collect();
                break;
            case 3:
                result = Cal_Solve();
                break;
            case 4:
                Cal_Abort();
                break;
            case 5:
                Tilt_RestartCalibration();
                st.calibrated = 0;
                cal_params.flags &= ~1u;
                break;
            }
            cal_status.error = result;
            calibration_op = 0;
        }
        Cal_Update(a, g);
        if (cal_status.state == CAL_SOLVING)
            Cal_Step();
        if (cal_params.flags & 2)
            Cal_Apply(a);
        if (!st.calibrated && warmup > 200) {
            float bias[3];
            int progress = Tilt_Calibrate(g, a, bias);
            if (progress < 0)
                st.cal_bad++;
            if (progress > 0) {
                for (unsigned j = 0; j < 3; j++)
                    st.bias[j] = cal_params.gyro_bias[j] = bias[j];
                cal_params.flags |= 1;
                st.calibrated = 1;
            }
        }
        for (int i = 0; i < 3; i++)
            g[i] -= st.bias[i];
        uint32_t start = cyc();
        int clipped = fabsf(g[0]) >= 1930 || fabsf(g[1]) >= 1930 || fabsf(g[2]) >= 1930;
        int ok = Tilt_Update(g, a, delta >= 1500 ? .001f : delta * .000001f, clipped, q);
        uint32_t end = cyc();
        record(&compute, end - start);
        record(&acquire, d - t);
        record(&dispatch, now - d);
        record(&total, end - t);
        if (!ok || !isfinite(q[0] + q[1] + q[2] + q[3])) {
            Tilt_Reset();
            warmup = 0;
            st.valid = 0;
            continue;
        }
        /* Low group delay for angular rate, chosen by replay through the S288 policy.
           Accelerometer here is diagnostic. The attitude path above sees the full sample rate. */
        float alpha = publish_hz == 50 ? .12f : .22f;
        for (unsigned i = 0; i < 3; i++) {
            st.g[i] = warmup ? st.g[i] + .50f * (g[i] - st.g[i]) : g[i];
            st.a[i] = warmup ? st.a[i] + alpha * (a[i] - st.a[i]) : a[i];
        }
        if (warmup < 1000)
            warmup++;
        for (int i = 0; i < 4; i++)
            st.q[i] = q[i];
        st.valid = warmup >= 64 && delta < 1500 && delta > 500 && !clipped;
        st.sample_us = u;
        __DMB();
        st.samples = seq;
        unsigned period = 1000000u / publish_hz;
        if (!due || (int32_t)(u - due) >= 0) {
            due = (!due || u - due >= period) ? u + period : due + period;
            host_send();
        }
    }
}
