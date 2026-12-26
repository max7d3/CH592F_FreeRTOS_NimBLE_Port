/*
 * ch592_place.h: where the port's code runs, RAM (.highcode) or flash.
 *
 * CH592_RAM_TIERS (syscfg.yml), 0..4, is the number of tiers that go from RAM to flash:
 *   CH592_T0_FN  code that runs only at boot (no user)
 *   CH592_T1_FN  code that runs after the radio's time-critical step, or when a window is over
 *   CH592_T2_FN  code before a busy-wait on an absolute time, which absorbs the slower flash
 *   CH592_T3_FN  code before a distant deadline (phy_tx_end_isr: due in 124 us, takes ~20 us)
 * All are noinline: GCC must not copy a flash function into a caller in RAM.
 *
 * Tiers 1..3 in flash are compiled at -O2, which runs 13-27 % faster from flash than -Os.
 * CH592_FLASH_O2 = 0 leaves them at the build's optimization level.
 */
#ifndef CH592_PLACE_H
#define CH592_PLACE_H

#include "syscfg/syscfg.h"
#include "system_ch592.h"

#define CH592_RAM_TIERS     MYNEWT_VAL(CH592_RAM_TIERS)

#define CH592_FLASH_FN      __attribute__((noinline))
#ifndef CH592_FLASH_O2
#define CH592_FLASH_O2      1
#endif
#if CH592_FLASH_O2
#define CH592_FLASH_FAST_FN __attribute__((noinline, optimize("O2")))
#else
#define CH592_FLASH_FAST_FN CH592_FLASH_FN
#endif
#define CH592_RAM_FN        __HIGH_CODE __attribute__((noinline))

#if CH592_RAM_TIERS >= 1
#define CH592_T0_FN         CH592_FLASH_FN
#else
#define CH592_T0_FN         CH592_RAM_FN
#endif

/*
 * Not used. The clock switch and the DataFlash commands run from the overlay at the bottom of the
 * interrupt stack, with SYSTEM_OVL_CLK_FN and SYSTEM_OVL_DF_FN (system_ch592.h).
 */
#define CH592_OVERLAY       0
#define CH592_OVL_CLK_FN    CH592_RAM_FN
#define CH592_OVL_DF_FN     CH592_RAM_FN

#if CH592_RAM_TIERS >= 2
#define CH592_T1_FN         CH592_FLASH_FAST_FN
#else
#define CH592_T1_FN         CH592_RAM_FN
#endif

#if CH592_RAM_TIERS >= 3
#define CH592_T2_FN         CH592_FLASH_FAST_FN
#else
#define CH592_T2_FN         CH592_RAM_FN
#endif

#if CH592_RAM_TIERS >= 4
#define CH592_T3_FN         CH592_FLASH_FAST_FN
#else
#define CH592_T3_FN         CH592_RAM_FN
#endif

#endif /* CH592_PLACE_H */
