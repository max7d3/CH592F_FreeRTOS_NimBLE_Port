/*
 * system_ch592.c: clock, DC-DC converter, delays and reset of the CH592, by register access.
 *
 * The sequences are those of SetSysClock() and PWR_DCDCCfg() in WCH's CH592 EVT (CH59x_sys.c,
 * CH59x_pwr.c). The clock is always 60 MHz (SYSTEM_CORE_CLOCK_HZ).
 */
#include "system_ch592.h"

#ifndef DCDC_ENABLE
#define DCDC_ENABLE 0
#endif

/*
 * SetSysClock(CLK_SOURCE_PLL_60MHz). Runs in RAM, from the overlay, because it changes the flash
 * clock and timing. It must not call or read anything in flash (safe_access_* are always_inline).
 */
#define SYSTEM_CLK_PLL_DIV  0x08        /* 480 MHz / 8 */

SYSTEM_OVL_CLK_FN
static void system_clock_60mhz(void)
{
    uint32_t irq;

    irq = safe_access_enter();
    R8_PLL_CONFIG &= ~(1 << 5);
    safe_access_exit(irq);

    irq = safe_access_enter();
    R32_CLK_SYS_CFG = (1 << 6) | SYSTEM_CLK_PLL_DIV | RB_TX_32M_PWR_EN | RB_PLL_PWR_EN;
    __nop();
    __nop();
    __nop();
    __nop();
    safe_access_exit(irq);

    irq = safe_access_enter();
    R8_FLASH_CFG = 0x52;        /* flash timing for PLL clocks */
    safe_access_exit(irq);

    /* drive strength of the flash clock */
    irq = safe_access_enter();
    R8_PLL_CONFIG |= 1 << 7;
    safe_access_exit(irq);
}

_Static_assert(SYSTEM_CORE_CLOCK_HZ == 480000000u / SYSTEM_CLK_PLL_DIV, "SYSTEM_CORE_CLOCK_HZ: the PLL divider");

/* ---- overlay (Link.ld: .ovl_clk and .ovl_df, both at _ovl_vma) ---- */
extern uint32_t __load_start_ovl_clk[], __load_stop_ovl_clk[];
extern uint32_t __load_start_ovl_df[], __load_stop_ovl_df[];
extern uint32_t _ovl_vma[], _ovl_end[];

/*
 * Both functions run in RAM, but not in the overlay. In flash the loop takes 377 us for 576 B, with
 * every interrupt off, because each read of the image stalls the loop's own fetch. The pointers are
 * volatile, so that the compiler does not replace the loops by memcpy() or memset().
 */
__HIGH_CODE __attribute__((noinline)) void system_ovl_load(system_ovl_t which)
{
    const volatile uint32_t *src = which == SYSTEM_OVL_CLK ? __load_start_ovl_clk : __load_start_ovl_df;
    const uint32_t *end = which == SYSTEM_OVL_CLK ? __load_stop_ovl_clk : __load_stop_ovl_df;
    volatile uint32_t *dst = _ovl_vma;

    while (src < end)
    {
        *dst++ = *src++;
    }

    __asm__ volatile("fence.i" ::: "memory");
}

__HIGH_CODE __attribute__((noinline)) void system_ovl_unload(void)
{
    for (volatile uint32_t *w = _ovl_vma; w < _ovl_end; w++)
    {
        *w = SYSTEM_STACK_FILL;
    }
}

/*
 * WCH's PWR_DCDCCfg(ENABLE) first reads a hardware information bit (FLASH_EEPROM_CMD) and returns
 * if the chip does not support DC-DC. That check is left out here.
 */
void system_dcdc_enable(void)
{
    uint16_t adj  = R16_AUX_POWER_ADJ | RB_DCDC_CHARGE;
    uint16_t plan = R16_POWER_PLAN | RB_PWR_DCDC_PRE;
    uint32_t irq;

    irq = safe_access_enter();
    R16_AUX_POWER_ADJ = adj;
    R16_POWER_PLAN = plan;
    safe_access_exit(irq);

    delay_us(10);

    irq = safe_access_enter();
    R16_POWER_PLAN |= RB_PWR_DCDC_EN;
    safe_access_exit(irq);
}

void delay_us(uint32_t us)
{
    uint32_t start = systick_now();
    uint32_t ticks = us * (SystemCoreClock / 1000000u);

    while((uint32_t)(systick_now() - start) < ticks)
    {
    }
}

void delay_ms(uint32_t ms)
{
    while(ms--)
        delay_us(1000);
}

/*
 * Every interrupt off, the watchdog reset on (WCH's WWDG_SetCounter(0) and WWDG_ResetCfg(ENABLE)),
 * no feed: the chip resets after 256 counts of Fsys / 131072, ~0.56 s, with R8_RESET_STATUS =
 * watchdog. Uses neither the overlay nor a flash command, so it works on every fatal path.
 */
void system_reset(void)
{
    uint8_t ctrl;

    __asm__ volatile("csrc 0x800, %0" : : "r"(0x88u) : "memory");
    __nop();
    __nop();
    __nop();

    R8_WDOG_COUNT = 0;
    ctrl = R8_RST_WDOG_CTRL | RB_WDOG_RST_EN;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
    __nop();
    __nop();
    R8_RST_WDOG_CTRL = ctrl;
    R8_SAFE_ACCESS_SIG = 0;

    for (;;)
    {
    }
}

void SystemInit(void)
{
    /*
     * SysTick counts up from 0 at the core clock, without reload and interrupt. The delays and the
     * BLE port need it that way.
     */
    SysTick->CTLR = 0;
    SysTick->CTLR = SysTick_CTLR_INIT | SysTick_CTLR_STCLK | SysTick_CTLR_STE;

#if DCDC_ENABLE
    system_dcdc_enable();
#endif

    /*
     * main() runs at the top of the interrupt stack, the overlay is at its bottom. Interrupts are
     * off until the scheduler starts.
     */
    system_ovl_load(SYSTEM_OVL_CLK);
    system_clock_60mhz();
    system_ovl_unload();
}
