#include "wch_pwr.h"

#include "system_ch592.h"
#include "wch_df.h"

/*
 * Register sequences of WCH's LowPower_Sleep() (CH59x_pwr.c), HAL_SleepInit() (HAL/sleep.c, its
 * first write) and HSECFG_Current() (CH59x_clk.c).
 *
 * Two differences in wch_pwr_sleep(): LowPower_Sleep() leaves the flash idle with GetMACAddress(),
 * here wch_df_flash_idle() does it; and the wfi is the caller's wait().
 */

#define WCH_PWR_HSE_RCUR_100    1           // HSE_RCur_100
#define WCH_PWR_SCTLR_DEEP      (1u << 2)   // PFIC_SCTLR SLEEPDEEP
#define WCH_PWR_SCTLR_WFITOWFE  (1u << 3)   // PFIC_SCTLR WFITOWFE: wfi acts as wfe
#define WCH_PWR_PLL_OFF         (1u << 5)   // R8_PLL_CONFIG bit 5, without a name in WCH's header
#define WCH_PWR_PRE_CFG_1406US  (2u << 11)  // RB_XT_PRE_CFG = 10b: the HSE starts 1.406 ms early

void wch_pwr_wake_enable(uint8_t src)
{
    uint32_t irq = safe_access_enter();

    R8_SLP_WAKE_CTRL |= src;
    safe_access_exit(irq);
}

void wch_pwr_hse_current_100(void)
{
    uint8_t c = (uint8_t)((R8_XT32M_TUNE & 0xFCu) | (WCH_PWR_HSE_RCUR_100 & 0x03u));
    uint32_t irq = safe_access_enter();

    R8_XT32M_TUNE = c;
    safe_access_exit(irq);
}

// In RAM: the flash is off from the wfi until the wake-up
__HIGH_CODE void wch_pwr_sleep(uint16_t rm, void (*wait)(void))
{
    uint8_t x32k;
    uint8_t x32m;
    uint16_t plan;
    uint32_t irq;

    wch_df_flash_idle();

    x32k = R8_XT32K_TUNE;
    x32m = (uint8_t)(R8_XT32M_TUNE | 0x03u);        // the HSE at 150 % current

    if (R16_RTC_CNT_32K > 0x3FFFu)
    {
        x32k = (uint8_t)((x32k & 0xFCu) | 0x01u);   // WCH: LSE at 100 % current past 0.5 s of the 2 s step
    }

    irq = safe_access_enter();
    R8_BAT_DET_CTRL = 0;                // battery detector off
    safe_access_exit(irq);

    irq = safe_access_enter();
    R8_XT32K_TUNE = x32k;
    R8_XT32M_TUNE = x32m;
    safe_access_exit(irq);

    irq = safe_access_enter();
    R16_POWER_PLAN &= ~RB_XT_PRE_EN;
    safe_access_exit(irq);

    PFIC->SCTLR |= WCH_PWR_SCTLR_DEEP;

    plan = (uint16_t)((R16_POWER_PLAN & (RB_PWR_DCDC_EN | RB_PWR_DCDC_PRE)) | rm |
                      RB_PWR_PLAN_EN | RB_PWR_CORE | WCH_PWR_PRE_CFG_1406US);

    irq = safe_access_enter();
    R8_SLP_POWER_CTRL |= RB_RAM_RET_LV;
    R16_POWER_PLAN = plan;
    safe_access_exit(irq);

    if ((rm & RB_XT_PRE_EN) == 0)
    {
        irq = safe_access_enter();
        R8_PLL_CONFIG |= WCH_PWR_PLL_OFF;
        safe_access_exit(irq);
    }

    PFIC->SCTLR &= ~WCH_PWR_SCTLR_WFITOWFE;     // as WCH's __WFI() does before its wfi
    wait();

    irq = safe_access_enter();
    R16_POWER_PLAN &= ~RB_XT_PRE_EN;
    safe_access_exit(irq);

    if ((rm & RB_XT_PRE_EN) == 0)
    {
        irq = safe_access_enter();
        R8_PLL_CONFIG &= ~WCH_PWR_PLL_OFF;
        safe_access_exit(irq);
        delay_us(20);
    }
}
