#include "bridge.h"
#include "slots.h"
volatile Status st;
volatile uint32_t imu_beat, motor_beat, host_beat;
volatile uint32_t publish_hz = 100;
volatile Stat acquire, dispatch, compute, total;
TaskHandle_t sensor, servo, host;
static volatile uint32_t sleeping, sleep_start, idle_us;
static uint32_t last, prev_idle;
void wake(void) {
    if (sleeping) {
        idle_us += us() - sleep_start;
        sleeping = 0;
    }
}
void vApplicationIdleHook(void) {
    /* Stack scans are linear. Run them preemptibly below all real-time work. */
    static uint32_t last_check;
    if (st.ticks - last_check >= 500 && sensor && servo && host) {
        last_check = st.ticks;
        st.stack_imu = uxTaskGetStackHighWaterMark(sensor) * sizeof(StackType_t);
        st.stack_servo = uxTaskGetStackHighWaterMark(servo) * sizeof(StackType_t);
        st.stack_host = uxTaskGetStackHighWaterMark(host) * sizeof(StackType_t);
    }
    __disable_irq();
    sleep_start = us();
    sleeping = 1;
    __DSB();
    __WFI();
    wake();
    __enable_irq();
}
static TaskHandle_t control;
static volatile uint32_t guard_pending;
static void monitor_running_task(void) {
    /* Only count actual execution at consecutive ticks. Waiting for an interrupt
       or sleeping between polls does not consume a task's CPU budget. */
    static uint32_t prev, beat, consecutive;
    TaskHandle_t running = xTaskGetCurrentTaskHandle();
    uint32_t bit = (running == sensor) ? STUCK_IMU : ((running == servo) ? STUCK_MOTOR : 0);
    uint32_t progress = (bit == STUCK_IMU) ? imu_beat : motor_beat;
    if (!bit || (st.fault & bit) || bit != prev || progress != beat)
        consecutive = 0;
    else if (++consecutive == 2) {
        guard_pending |= bit;
        BaseType_t w = pdFALSE;
        vTaskNotifyGiveFromISR(control, &w);
        portYIELD_FROM_ISR(w);
    }
    prev = bit;
    beat = progress;
}
void vApplicationTickHook(void) {
    st.ticks++;
    motor_watchdog();
    if (st.boot >= 2 && sensor && servo && host)
        monitor_running_task();
    if (st.ticks % 1000 == 0) {
        uint32_t t = us(), elapsed = t - last, d = idle_us - prev_idle;
        if (elapsed)
            st.busy_permil = d > elapsed ? 0 : 1000 - (d * 1000u / elapsed);
        last = t;
        prev_idle = idle_us;
        st.last_us = t;
    }
}
void delay_us(uint32_t n) {
    uint32_t t = cyc();
    while (cyc() - t < n * MHZ) {
    }
}
void power_down(void) { GPIOB->clr = GPIO_PINS_12; }
void fail(uint32_t code) {
    __disable_irq();
    power_down();
    st.fault = code;
    __DSB();
    NVIC_SystemReset();
}
void NMI_Handler(void) { fail(0xC10C); }
void HardFault_Handler(void) { fail(0xF0000000 | SCB->CFSR); }
void vApplicationStackOverflowHook(TaskHandle_t x, char *n) {
    (void)x;
    (void)n;
    fail(0xf001);
}
static void clocks(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    power_down();
    gpio_init_type io;
    gpio_default_para_init(&io);
    io.gpio_mode = GPIO_MODE_OUTPUT;
    io.gpio_pins = GPIO_PINS_12;
    gpio_init(GPIOB, &io);
    flash_psr_set(FLASH_WAIT_CYCLE_6);
    crm_periph_clock_enable(CRM_PWC_PERIPH_CLOCK, TRUE);
    pwc_ldo_output_voltage_set(PWC_LDO_OUTPUT_1V3);
    uint32_t start = cyc();
    /* Allow 100 ms at the reset clock before falling back to HICK. */
    crm_clock_source_enable(CRM_CLOCK_SOURCE_HEXT, TRUE);
    while (crm_flag_get(CRM_HEXT_STABLE_FLAG) != SET && cyc() - start < 800000u) {
    }
    st.hext_cycles = cyc() - start;
    st.clock_source = crm_flag_get(CRM_HEXT_STABLE_FLAG) == SET;
    if (st.clock_source)
        crm_pll_config(CRM_PLL_SOURCE_HEXT, 108, 3, CRM_PLL_FP_4);
    else
        crm_pll_config(CRM_PLL_SOURCE_HICK, 108, 1, CRM_PLL_FP_4);
    crm_pllu_div_set(CRM_PLL_FU_18);
    crm_apb1_div_set(CRM_APB1_DIV_2);
    crm_apb2_div_set(CRM_APB2_DIV_1);
    crm_clock_source_enable(CRM_CLOCK_SOURCE_PLL, TRUE);
    start = cyc();
    while (crm_flag_get(CRM_PLL_STABLE_FLAG) != SET)
        if (cyc() - start > 1600000)
            fail(2);
    crm_auto_step_mode_enable(TRUE);
    crm_sysclk_switch(CRM_SCLK_PLL);
    while (crm_sysclk_switch_status_get() != CRM_SCLK_PLL)
        if (cyc() - start > 3000000)
            fail(3);
    crm_auto_step_mode_enable(FALSE);
    system_core_clock_update();
    st.clock = system_core_clock;
    if (st.clock_source)
        crm_clock_failure_detection_enable(TRUE);
    if (st.clock != 216000000)
        fail(4);
    crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK, TRUE);
    tmr_32_bit_function_enable(TMR2, TRUE);
    tmr_base_init(TMR2, 0xffffffffu, 215);
    tmr_counter_enable(TMR2, TRUE);
    NVIC_SetPriorityGrouping(3);
}
#define TASK(name, size, entry, pri)                                                                         \
    static StaticTask_t name##_tcb;                                                                          \
    static StackType_t name##_stack[size];                                                                   \
    name = xTaskCreateStatic(entry, #name, size, NULL, pri, name##_stack, &name##_tcb)

void reboot(uint32_t reason) {
    power_down();
    __disable_irq();
    MAIL[0] = 0;
    MAIL[1] = APP_SLOT;
    MAIL[2] = ~reason;
    MAIL[3] = ~(uint32_t)APP_SLOT;
    __DMB();
    MAIL[0] = reason;
    __DSB();
    NVIC_SystemReset();
}

static void supervise(void *p) {
    (void)p;
    control = xTaskGetCurrentTaskHandle();
    const Header *meta = (const Header *)(APP_SLOT == SLOT_A ? META_A : META_B);
    const int trial = meta->confirmed != 0xc011f18au;
    uint32_t init_time = us(), last_host = 0, previous = init_time;
    st.boot = 2;
    TASK(sensor, 1280, sensor_task, 5);
    TASK(servo, 896, motor_task, 4);
    TASK(host, 768, host_task, 3);

    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(25));
        /* Boot leaves the independent watchdog running. Service it only when
         * scheduling and UART processing still make progress. */
        uint32_t now = us();
        if (host_beat != last_host && now != previous) {
            previous = now;
            last_host = host_beat;
            wdt_counter_reload();
        }
        if (trial) {
            if (us() - init_time >= 6000000u)
                reboot(0);
        }
        taskENTER_CRITICAL();
        unsigned stuck = guard_pending;
        guard_pending = 0;
        taskEXIT_CRITICAL();
        if (stuck) {
            st.fault |= stuck;
            if (stuck & STUCK_IMU) {
                st.valid = 0;
                st.health = 16;
                NVIC_DisableIRQ(EXINT0_IRQn);
                NVIC_DisableIRQ(DMA1_Channel1_IRQn);
                DMA1_CHANNEL1->ctrl_bit.chen = 0;
                DMA1_CHANNEL2->ctrl_bit.chen = 0;
                GPIOA->scr = GPIO_PINS_4;
                vTaskSuspend(sensor);
            }
            if (stuck & STUCK_MOTOR) {
                motor_quarantine();
                vTaskSuspend(servo);
            }
        }
    }
}
int main(void) {
    st.boot = 1;
    __enable_irq();
    clocks();
    /* Independent of SysTick. A stalled scheduler cannot refresh the watchdog. */
    wdt_register_write_enable(TRUE);
    wdt_divider_set(WDT_CLK_DIV_32);
    wdt_reload_value_set(199);
    uint32_t start = cyc();
    while (wdt_flag_get(WDT_DIVF_UPDATE_FLAG | WDT_RLDF_UPDATE_FLAG) != RESET) {
        if (cyc() - start > MHZ * 5000u)
            fail(6);
    }
    wdt_counter_reload();
    TASK(control, 512, supervise, 6);

    vTaskStartScheduler();
    fail(5);
}
#ifndef __ARMCC_VERSION
void _init(void) {}
#endif
