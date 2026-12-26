/*
 * system_ch592.h: clock, DC-DC converter, delays, reset, protected-register access, RAM overlay and
 * function attributes, in place of WCH's StdPeriphDriver and libISP592.a. Register names are WCH's
 * (CH592SFR.h).
 */
#ifndef SYSTEM_CH592_H
#define SYSTEM_CH592_H

#include <stdint.h>
#include "CH592SFR.h"
#include "core_riscv.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Linked into RAM (.highcode, copied by the startup code). For interrupt handlers and time-critical
 * code, because flash is slower than the core, and for code that runs while the flash is busy, off
 * or reconfigured.
 */
#ifndef __HIGH_CODE
#define __HIGH_CODE __attribute__((section(".highcode")))
#endif

/*
 * Empty: peripheral handlers (TMR0_IRQHandler ... WDOG_BAT_IRQHandler) are plain C functions.
 * freertos_irq_entry (portASM.S) calls them on the interrupt stack and returns from the interrupt.
 * Defined unconditionally, because an interrupt attribute on such a handler would return to the
 * task on the wrong stack.
 */
#undef __INTERRUPT
#define __INTERRUPT

/*
 * For handlers the core enters directly: the core vectors (NMI, HardFault, ecall, ebreak) and VTF
 * fast interrupts (PFIC_VTFADDR). They run on the current stack, which can be a task's. The
 * hardware prologue/epilogue saves the registers (intsyscr bit 0, set by the startup code).
 */
#ifndef __INTERRUPT_DIRECT
#define __INTERRUPT_DIRECT __attribute__((interrupt("WCH-Interrupt-fast")))
#endif

/*
 * Protected registers (RWA / SAM in CH592SFR.h) accept a write only for ~16 core cycles after the
 * signature 0x57, 0xA8 is written to R8_SAFE_ACCESS_SIG. Every interrupt is off in between, the
 * zero-latency ones too (csr 0x800 = gintenr, bit 3 = MIE): keep the protected part short.
 *     irq = safe_access_enter(); R8_xxx = ...; safe_access_exit(irq);
 */
__attribute__((always_inline)) static inline uint32_t safe_access_enter(void)
{
    uint32_t irq = read_csr(0x800);

    if(irq & 0x08)
        write_csr(0x800, irq & ~0x08u);

    __nop();
    __nop();
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
    __nop();
    __nop();

    return irq;
}

__attribute__((always_inline)) static inline void safe_access_exit(uint32_t irq)
{
    R8_SAFE_ACCESS_SIG = 0;
    /*
     * MPIE (0x80) is restored too. An interrupt taken in the pipeline shadow of the enter's write
     * enters with MIE = 0 and leaves MPIE = 0. Inside a handler, MPIE is the interrupted code's
     * MIE, which the handler's mret restores.
     */
    write_csr(0x800, read_csr(0x800) | (irq & 0x88));
    __nop();
    __nop();
}

/*
 * The core clock: always 60 MHz from the PLL, the clock the radio margins are measured at
 * (ch592_port.h). A constant, so SystemCoreClock / 1000000 is computed at compile time.
 */
#define SYSTEM_CORE_CLOCK_HZ    60000000u
#define SystemCoreClock         SYSTEM_CORE_CLOCK_HZ

/*
 * Call first in main(): the DC-DC converter if built with DCDC_ENABLE=1 (defines in
 * project.toml), 60 MHz from the PLL, SysTick free running. The kernel's tick is TMR3.
 */
void SystemInit(void);

/*
 * The overlay holds code that must run from RAM, but only at boot or with every interrupt off. It
 * is at the bottom of the interrupt stack (Link.ld) and copied in before each use:
 *   SYSTEM_OVL_CLK  the clock switch, in SystemInit()
 *   SYSTEM_OVL_DF   the DataFlash commands (device/hal/wch_df.c)
 * Load, run and unload it in one section with every interrupt off, so that no handler is on that
 * stack. Before the scheduler, main() uses the top of the same stack: its frames must not reach the
 * overlay (Link.ld).
 * system_ovl_unload() fills the area with SYSTEM_STACK_FILL, because ch592_port_get_stats()
 * measures the interrupt stack's use by this fill.
 */
#define SYSTEM_STACK_FILL       0xA5A5A5A5u

typedef enum
{
    SYSTEM_OVL_CLK = 0,
    SYSTEM_OVL_DF = 1,

}system_ovl_t;

#define SYSTEM_OVL_CLK_FN       __attribute__((section(".ovl_clk"), noinline))
#define SYSTEM_OVL_DF_FN        __attribute__((section(".ovl_df"), noinline))

void system_ovl_load(system_ovl_t which);
void system_ovl_unload(void);

/*
 * Internal DC-DC converter on. Only for boards with the inductor on the VDCID pin: without it the
 * core browns out at once.
 */
void system_dcdc_enable(void);

/*
 * Low word of the 64-bit SysTick counter. Wraps after 2^32 cycles (71 s at 60 MHz); an unsigned
 * difference handles one wrap.
 */
static inline uint32_t systick_now(void)
{
    return *(volatile uint32_t *)&SysTick->CNT;
}

/* Busy-wait on SysTick, for short waits and before the scheduler. In a task use vTaskDelay(). */
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

/*
 * Reset through the watchdog: every interrupt off, then the reset ~0.56 s later. For an immediate
 * software reset: wch_df_chip_reset() (device/hal/wch_df.h).
 */
void system_reset(void) __attribute__((noreturn));

#ifdef __cplusplus
}
#endif

#endif /* SYSTEM_CH592_H */
