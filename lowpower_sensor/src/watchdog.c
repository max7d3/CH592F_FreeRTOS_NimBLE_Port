// watchdog.c: the watchdog, fed from TMR0 (watchdog.h)

#include "watchdog.h"

#include "system_ch592.h"

#if (APP_WATCHDOG == 1)

// In RAM: code in flash runs 3-7 times slower, and this handler interrupts everything
__HIGH_CODE void TMR0_IRQHandler(void)
{
    R8_TMR0_INT_FLAG = RB_TMR_IF_CYC_END;
    R8_WDOG_COUNT = 0;              // WCH's WWDG_SetCounter(0): ~0.56 s from here
}

void watchdog_start(void)
{
    uint8_t ctrl;
    uint32_t irq;

    // WCH's WWDG_SetCounter(0) and WWDG_ResetCfg(ENABLE); the control register needs the safe access
    R8_WDOG_COUNT = 0;
    ctrl = R8_RST_WDOG_CTRL | RB_WDOG_RST_EN;
    irq = safe_access_enter();
    R8_RST_WDOG_CTRL = ctrl;
    safe_access_exit(irq);

    // TMR0: an interrupt every SystemCoreClock / WATCHDOG_FEED_HZ cycles
    R32_TMR0_CNT_END = SystemCoreClock / WATCHDOG_FEED_HZ;
    R8_TMR0_CTRL_MOD = RB_TMR_ALL_CLEAR;
    R8_TMR0_CTRL_MOD = RB_TMR_COUNT_EN;
    R8_TMR0_INT_FLAG = RB_TMR_IF_CYC_END;
    R8_TMR0_INTER_EN |= RB_TMR_IE_CYC_END;

    PFIC->IPRIOR[TMR0_IRQn] = 0x00;     // zero latency
    PFIC->IENR[TMR0_IRQn >> 5] = 1u << (TMR0_IRQn & 0x1F);
}

#endif
