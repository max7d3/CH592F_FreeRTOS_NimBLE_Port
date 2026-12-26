#pragma once

/*
 * wch_pwr: the CH592's Sleep mode, with the register sequences of WCH's LowPower_Sleep(),
 * HAL_SleepInit() and HSECFG_Current().
 *
 * In Sleep the core, the RAM and the RF configuration keep their power. The clocks stop (core,
 * SysTick, timers, watchdog) and the flash is off. The baseband and the link-layer engine lose
 * their registers; ble_phy_ch592_sleep_exit() initialises them again. SysTick's CTLR is cleared;
 * the caller restores it.
 *
 * The RTC runs on. Its compare (R32_RTC_TRIG) or a GPIO pin wakes the chip, if enabled with
 * wch_pwr_wake_enable(). With RB_XT_PRE_EN the 32 MHz crystal (HSE) starts 1.4 ms before the core,
 * which then runs on the PLL ~1.5 ms after the RTC event.
 */

#include <stdint.h>

#include "CH592SFR.h"

// Keep both RAM blocks and the RF configuration, start the HSE early (as WCH's CH59x_LowPower)
#define WCH_PWR_SLEEP_RM        (RB_PWR_RAM2K | RB_PWR_RAM24K | RB_PWR_EXTEND | RB_XT_PRE_EN)

// WCH's WAKE_UP_RTC_MAX_TIME, 1.6 ms: the RTC event comes this long before the code must run
#define WCH_PWR_WAKE_TICKS      52

// WCH's SLEEP_RTC_MIN_TIME, 1 ms: the shortest useful Sleep
#define WCH_PWR_MIN_TICKS       33

// Add wake-up sources: RB_SLP_RTC_WAKE, RB_SLP_GPIO_WAKE (R8_SLP_WAKE_CTRL)
void wch_pwr_wake_enable(uint8_t src);

/*
 * LowPower_Sleep(rm): one Sleep, returns after the wake-up. wait() executes the wfi; it must be in
 * RAM, because the flash has no power until the wake-up.
 * rm must contain RB_XT_PRE_EN: without it the function ends in delay_us(), which needs SysTick.
 * SLEEPDEEP stays set in PFIC_SCTLR: clear it before the wfi of a light sleep.
 */
void wch_pwr_sleep(uint16_t rm, void (*wait)(void));

// HSECFG_Current(HSE_RCur_100): the HSE back to 100 % current; wch_pwr_sleep() leaves it at 150 %
void wch_pwr_hse_current_100(void);
