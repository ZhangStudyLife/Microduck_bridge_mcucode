/* Dedicated maintenance UART. CRC detects transfer errors, not malicious images. */
#include "at32f402_405.h"
#include "slots.h"
#include "protocol.h"
#include <string.h>
#ifndef __ARMCC_VERSION
void _init(void) {}
#endif
const void *getptr(uint32_t a) { return (const void *)a; }
static int allowed(uint32_t a, unsigned len) {
    return a >= SLOT_A && a < META_B + PAGE && len <= META_B + PAGE - a && !(a & 3u);
}
int erase_page(uint32_t addr) {
    if (!allowed(addr, PAGE) || (addr & (PAGE - 1)))
        return 0;
    wdt_counter_reload();
    flash_unlock();
    flash_flag_clear(FLASH_PRGMERR_FLAG | FLASH_EPPERR_FLAG);
    int ok = flash_sector_erase(addr) == FLASH_OPERATE_DONE;
    flash_lock();
    return ok;
}
int program(uint32_t addr, const void *buf, unsigned len) {
    if (!allowed(addr, len) || (len & 3u))
        return 0;
    flash_unlock();
    int ok = 1;
    for (unsigned i = 0; i < len && ok; i += 4) {
        uint32_t x;
        memcpy(&x, (const uint8_t *)buf + i, 4);
        ok = flash_word_program(addr + i, x) == FLASH_OPERATE_DONE && *(volatile uint32_t *)(addr + i) == x;
    }
    flash_lock();
    return ok;
}
static void jump(uint32_t a) {
    __disable_irq();
    USART4->ctrl1 = 0;
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk | SCB_ICSR_PENDSTCLR_Msk;
    for (unsigned i = 0; i < 3; i++) {
        NVIC->ICER[i] = 0xffffffffu;
        NVIC->ICPR[i] = 0xffffffffu;
    }
    __set_BASEPRI(0);
    __set_FAULTMASK(0);
    __set_CONTROL(0);
    SCB->VTOR = a;
    __DSB();
    __ISB();
    wdt_counter_reload();
    __asm volatile("ldr r1,[%0,#4]\nldr r0,[%0]\nmsr msp,r0\nbx r1" ::"r"(a) : "r0", "r1", "memory");
    __builtin_unreachable();
}
static int next_byte(uint8_t c) {
    uint8_t out[36];
    if (!boot_byte(c, DWT->CYCCNT, out))
        return 0;
    uint32_t start = DWT->CYCCNT;
    for (unsigned i = 0; i < 36; i++) {
        while (!(USART4->sts & USART_TDBE_FLAG)) {
            if (DWT->CYCCNT - start > 400000u)
                return 0;
        }
        USART4->dt = out[i];
    }
    while (!(USART4->sts & USART_TDC_FLAG)) {
        if (DWT->CYCCNT - start > 400000u)
            return 0;
    }
    if (out[8] == 5 && !out[9])
        NVIC_SystemReset();
    return !out[9];
}
int main(void) {
    uint32_t reason = MAIL[0], addr = MAIL[1], inv = MAIL[2];
    MAIL[0] = 0;
    MAIL[1] = 0;
    MAIL[2] = 0;
    uint32_t inv_addr = MAIL[3];
    MAIL[3] = 0;
    int watchdog = crm_flag_get(CRM_WDT_RESET_FLAG) == SET;
    if (crm_flag_get(CRM_SW_RESET_FLAG) != SET || reason != ~inv || addr != ~inv_addr ||
        (addr != SLOT_A && addr != SLOT_B))
        reason = 0;
    crm_flag_clear(CRM_ALL_RESET_FLAG);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    GPIOB->clr = GPIO_PINS_12;
    gpio_init_type io;
    gpio_default_para_init(&io);
    io.gpio_mode = GPIO_MODE_OUTPUT;
    io.gpio_pins = GPIO_PINS_12;
    gpio_init(GPIOB, &io);
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART4_PERIPH_CLOCK, TRUE);
    io.gpio_pins = GPIO_PINS_0 | GPIO_PINS_1;
    io.gpio_mode = GPIO_MODE_MUX;
    io.gpio_pull = GPIO_PULL_UP;
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE0, GPIO_MUX_8);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE1, GPIO_MUX_8);
    gpio_init(GPIOA, &io);
    system_core_clock_update();
    USART4->baudr = (system_core_clock + 57600) / 115200;
    USART4->ctrl1 = (1u << 13) | (1u << 3) | (1u << 2);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= 1;
    wdt_enable();
    wdt_register_write_enable(TRUE);
    wdt_divider_set(WDT_CLK_DIV_64);
    wdt_reload_value_set(750);
    wdt_counter_reload();
    uint32_t last = DWT->CYCCNT,
             interval = reason == MAIL_UPDATE ? 120000000u : (watchdog ? 960000u : 640000u);
    for (;;) {
        wdt_counter_reload();
        if ((uint32_t)(DWT->CYCCNT - last) > interval) {
            uint32_t slot = choose(reason == MAIL_CONFIRM ? addr : 0);
            if (slot)
                jump(slot);
            last = DWT->CYCCNT;
            interval = 120000000;
        }
        uint32_t flags = USART4->sts;
        if (flags & 15) {
            (void)USART4->dt;
            continue;
        }
        if ((flags & USART_RDBF_FLAG) && next_byte(USART4->dt)) {
            last = DWT->CYCCNT;
            interval = 120000000;
        }
    }
}
