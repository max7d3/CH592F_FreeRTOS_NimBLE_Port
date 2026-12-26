#pragma once

/*
 * wch_rtc: the RTC's 32 kHz clock source, and reads of its counter.
 *
 * Source: the internal RC oscillator (LSI), calibrated against the system clock, or an external
 * 32.768 kHz crystal (LSE). The RTC's compare, timer mode and interrupt belong to the BLE port
 * (hal_timer.c). The counter is not written here, so it runs on across a reset that keeps power.
 *
 * Counter: R32_RTC_CNT_32K = (cnt_2s << 16) | cnt_32k counts 32 kHz cycles and wraps at
 * WCH_RTC_WRAP (43200 * 65536), once a day. cnt_d counts the wraps, 14 bits.
 *
 * Frequency: 32768 Hz on both sources, so that os_cputime and the day wrap are the same. WCH
 * calibrates the LSI to 32000 Hz (CAB_LSIFQ).
 *
 * Accuracy: WCH assumes 50 ppm for the crystal; -98 ppm is measured on one board. The LSI is within
 * -290..+180 ppm at room temperature when calibrated every 2 minutes, as the BLE port does
 * (ch592_port.h), and up to ~1000 ppm off after the first calibration at boot.
 *
 * Rules:
 *   - Call the init functions before the BLE stack starts, from main() or one task. They busy-wait
 *     on SysTick and are not reentrant.
 *   - Protected-register writes switch every interrupt off for a few cycles. wch_rtc_autotune()
 *     also keeps them off for up to ~65 us at a time, up to 5 times.
 *   - The getters can be called from anywhere, interrupts included.
 */

#include <stdint.h>

#define WCH_RTC_FREQ_LSE        32768u          // Hz, the crystal
#define WCH_RTC_FREQ_LSI        32768u          // Hz, the RC after calibration

#define WCH_RTC_WRAP            0xA8C00000u     // cycles: the counter runs 0 .. WCH_RTC_WRAP - 1
#define WCH_RTC_DAY_MASK        0x3FFFu         // cnt_d is 14 bits

// How long wch_rtc_init_ext() waits for the crystal. A start can take more than 2 s.
#ifndef WCH_RTC_LSE_TIMEOUT_MS
#define WCH_RTC_LSE_TIMEOUT_MS  5000
#endif

typedef enum
{
    WCH_RTC_OK = 0,             // no error
    WCH_RTC_ERR = 1,            // generic error: a protected write did not take
    WCH_RTC_ERR_PARAM = 2,      // load or drive out of range
    WCH_RTC_ERR_LSE = 3,        // the crystal did not start within WCH_RTC_LSE_TIMEOUT_MS
    WCH_RTC_ERR_SOURCE = 4,     // autotune: the RTC runs on the crystal, nothing to calibrate
    WCH_RTC_ERR_STOPPED = 5,    // the RTC does not count: no 32 kHz edge within 2 ms (wch_rtc_init: 10 ms)

}wch_rtc_err_t;

typedef enum
{
    WCH_RTC_SRC_LSI = 0,        // internal RC oscillator
    WCH_RTC_SRC_LSE = 1,        // external 32.768 kHz crystal

}wch_rtc_src_t;

// Crystal load capacitance (CL in its datasheet), R8_XT32K_TUNE bits 7:4
typedef enum
{
    WCH_RTC_LOAD_2PF = 0,
    WCH_RTC_LOAD_13PF = 1,
    WCH_RTC_LOAD_14PF = 2,
    WCH_RTC_LOAD_15PF = 3,
    WCH_RTC_LOAD_16PF = 4,
    WCH_RTC_LOAD_17PF = 5,
    WCH_RTC_LOAD_18PF = 6,
    WCH_RTC_LOAD_19PF = 7,
    WCH_RTC_LOAD_20PF = 8,
    WCH_RTC_LOAD_21PF = 9,
    WCH_RTC_LOAD_22PF = 10,
    WCH_RTC_LOAD_23PF = 11,
    WCH_RTC_LOAD_24PF = 12,
    WCH_RTC_LOAD_25PF = 13,
    WCH_RTC_LOAD_26PF = 14,
    WCH_RTC_LOAD_27PF = 15,

}wch_rtc_load_t;

/*
 * Crystal drive current, R8_XT32K_TUNE bits 1:0. WCH's HAL_TimeInit() starts with 200 %.
 * wch_pwr_sleep() lowers it to 100 %, as LowPower_Sleep() does.
 */
typedef enum
{
    WCH_RTC_DRIVE_70 = 0,       // 70 %
    WCH_RTC_DRIVE_100 = 1,      // 100 %
    WCH_RTC_DRIVE_140 = 2,      // 140 %
    WCH_RTC_DRIVE_200 = 3,      // 200 %

}wch_rtc_drive_t;

// RTC on the LSI: RC on, crystal off, one calibration (HAL_TimeInit, CLK_OSC32K = 1). About 5 ms.
wch_rtc_err_t wch_rtc_init(void);

/*
 * RTC on the crystal: crystal on, 10 ms, RTC switched to it, then its rate is measured against
 * SysTick until it is 32768 Hz +-0.1 %. Then the RC is switched off. Typically a few hundred ms.
 *
 * WCH_RTC_ERR_LSE if the crystal does not start within WCH_RTC_LSE_TIMEOUT_MS: R8_CK32K_CONFIG and
 * R8_XT32K_TUNE are restored, and the caller selects a source, e.g. with wch_rtc_init().
 */
wch_rtc_err_t wch_rtc_init_ext(wch_rtc_load_t load_c, wch_rtc_drive_t drive_i);

/*
 * wch_rtc_init_ext(), then wch_rtc_init() if the crystal does not start within
 * WCH_RTC_LSE_TIMEOUT_MS. wch_rtc_get_source() tells which one runs.
 */
wch_rtc_err_t wch_rtc_init_lse_or_lsi(wch_rtc_load_t load_c, wch_rtc_drive_t drive_i);

/*
 * Calibrate the LSI to WCH_RTC_FREQ_LSI against the system clock (WCH's Calibration_LSI(Level_64)):
 * a coarse step, then a fine one. Busy-waits ~5 ms. The system clock must come from the HSE or the
 * PLL. WCH_RTC_ERR_SOURCE if the RTC runs on the crystal.
 */
wch_rtc_err_t wch_rtc_autotune(void);

// The source the RTC counts, and its nominal frequency in Hz
wch_rtc_src_t wch_rtc_get_source(void);
uint32_t wch_rtc_get_freq(void);

/*
 * The whole counter, 0 .. WCH_RTC_WRAP - 1, read until two reads agree (WCH's RTC_GetCycle32k()).
 * Use this one for time: the parts below can tear when read one after the other.
 */
uint32_t wch_rtc_get_cycles(void);

/*
 * The parts: 32 kHz cycles within the 2 s step (0..65535), 2 s steps within the day (0..43199),
 * and days (0..16383).
 */
uint16_t wch_rtc_get_cnt_32k(void);
uint16_t wch_rtc_get_cnt_2s(void);
uint16_t wch_rtc_get_cnt_d(void);
