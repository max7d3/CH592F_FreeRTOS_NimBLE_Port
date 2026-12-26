#include "wch_rtc.h"

#include <stdbool.h>

#include "system_ch592.h"

/*
 * Register sequences of WCH's HAL_TimeInit() (HAL/rtc.c), and of LSECFG_Capacitance(),
 * Calibration_LSI(Level_64) and RTC_GetCycle32k() (CH59x_clk.c). Differences:
 *   - wch_rtc_init_ext() switches the RC off only after it has measured the crystal, so a dead
 *     crystal can be backed out of. WCH waits 10 ms and does not check.
 *   - wch_rtc_autotune() first checks that the RTC counts, because the calibration loops do not
 *     end otherwise.
 *   - The calibration keeps interrupts off from the start of a capture to the clear of its overflow
 *     count: at most two 32 kHz cycles, ~65 us. An interrupt longer than one overflow (0x3FFF
 *     cycles, 273 us at 60 MHz) there loses an overflow, the result is 0x3FFF cycles off, and the
 *     fine step applies it without a check.
 */

#define WCH_RTC_CAL_LEVEL       4           // Level_64: 64 cycles of 32 kHz, ~2 ms
#define WCH_RTC_CAL_COARSE      1           // RB_OSC_CNT_TOTAL 001: 2 cycles
#define WCH_RTC_CAB_LSIFQ       ((int32_t)WCH_RTC_FREQ_LSI)

#define WCH_RTC_EDGE_US         2000        // longest wait for a 32 kHz edge: ~65 cycles
#define WCH_RTC_START_US        10000       // the same in wch_rtc_init: the RC starts
#define WCH_RTC_MEASURE_CYCLES  3277        // ~100 ms at 32768 Hz
#define WCH_RTC_LSE_TOL_PPM     1000        // crystal accepted within +-0.1 %
#define WCH_RTC_LSE_STEP_MS     100         // one measurement of the crystal per step

// Interrupts off for a short wait on the hardware
static inline uint32_t wch_rtc_irq_off(void)
{
    uint32_t irq = read_csr(0x800);

    write_csr(0x800, irq & ~0x08u);
    __nop();
    __nop();

    return irq;
}

static inline void wch_rtc_irq_on(uint32_t irq)
{
    // MPIE too: see safe_access_exit() (system_ch592.h)
    write_csr(0x800, read_csr(0x800) | (irq & 0x88u));
    __nop();
    __nop();
}

// RTC_GetCycle32k. In RAM: the BLE port reads it in its interrupt paths.
__HIGH_CODE
uint32_t wch_rtc_get_cycles(void)
{
    uint32_t cycles;

    do
    {
        cycles = R32_RTC_CNT_32K;
    } while (cycles != R32_RTC_CNT_32K);

    return cycles;
}

uint16_t wch_rtc_get_cnt_32k(void)
{
    uint16_t cnt;

    do
    {
        cnt = R16_RTC_CNT_32K;
    } while (cnt != R16_RTC_CNT_32K);

    return cnt;
}

uint16_t wch_rtc_get_cnt_2s(void)
{
    uint16_t cnt;

    do
    {
        cnt = R16_RTC_CNT_2S;
    } while (cnt != R16_RTC_CNT_2S);

    return cnt;
}

uint16_t wch_rtc_get_cnt_d(void)
{
    uint32_t cnt;

    do
    {
        cnt = R32_RTC_CNT_DAY;
    } while (cnt != R32_RTC_CNT_DAY);

    return (uint16_t)(cnt & WCH_RTC_DAY_MASK);
}

wch_rtc_src_t wch_rtc_get_source(void)
{
    return (R8_CK32K_CONFIG & RB_CLK_OSC32K_XT) != 0 ? WCH_RTC_SRC_LSE : WCH_RTC_SRC_LSI;
}

uint32_t wch_rtc_get_freq(void)
{
    return wch_rtc_get_source() == WCH_RTC_SRC_LSE ? WCH_RTC_FREQ_LSE : WCH_RTC_FREQ_LSI;
}

// Cycles from a to b, across the wrap
static uint32_t wch_rtc_diff(uint32_t a, uint32_t b)
{
    return b >= a ? b - a : b + WCH_RTC_WRAP - a;
}

// Wait for the counter to step (a 32 kHz edge); false if none within timeout_us
static bool wch_rtc_wait_edge(uint32_t timeout_us, uint32_t *cycles)
{
    uint32_t start = systick_now();
    uint32_t limit = timeout_us * (SystemCoreClock / 1000000u);
    uint32_t c0 = wch_rtc_get_cycles();
    uint32_t c1;

    while ((c1 = wch_rtc_get_cycles()) == c0)
    {
        if ((uint32_t)(systick_now() - start) > limit)
        {
            return false;
        }
    }

    *cycles = c1;

    return true;
}

/*
 * The RTC's rate in Hz against SysTick, from one counter step to the step WCH_RTC_MEASURE_CYCLES
 * later. 0 if the RTC does not count or is far too slow.
 */
static uint32_t wch_rtc_measure_hz(void)
{
    uint32_t c0;
    uint32_t c1;
    uint32_t t0;
    uint32_t t1;
    uint32_t limit = SystemCoreClock / 4;           // 250 ms: slower than ~13 kHz

    if (wch_rtc_wait_edge(WCH_RTC_EDGE_US, &c0) != true)
    {
        return 0;
    }

    t0 = systick_now();

    do
    {
        c1 = wch_rtc_get_cycles();
        t1 = systick_now();

        if ((uint32_t)(t1 - t0) > limit)
        {
            return 0;
        }
    } while (wch_rtc_diff(c0, c1) < WCH_RTC_MEASURE_CYCLES);

    return (uint32_t)(((uint64_t)wch_rtc_diff(c0, c1) * SystemCoreClock + (uint32_t)(t1 - t0) / 2) / (uint32_t)(t1 - t0));
}

static bool wch_rtc_lse_ok(uint32_t hz)
{
    uint32_t tol = WCH_RTC_FREQ_LSE / (1000000u / WCH_RTC_LSE_TOL_PPM);

    return hz >= WCH_RTC_FREQ_LSE - tol && hz <= WCH_RTC_FREQ_LSE + tol;
}

// Calibration_LSI: start a capture (restart: stop the running one first), wait until it is enabled
static void wch_rtc_cal_start(bool restart)
{
    uint32_t irq;

    irq = safe_access_enter();

    if (restart == true)
    {
        R8_OSC_CAL_CTRL &= ~RB_OSC_CNT_EN;
    }

    R8_OSC_CAL_CTRL |= RB_OSC_CNT_EN;
    R16_OSC_CAL_CNT |= RB_OSC_CAL_OV_CLR;
    R16_OSC_CAL_CNT |= RB_OSC_CAL_IF;
    safe_access_exit(irq);

    while ((R8_OSC_CAL_CTRL & RB_OSC_CNT_EN) == 0)
    {
        irq = safe_access_enter();
        R8_OSC_CAL_CTRL |= RB_OSC_CNT_EN;
        safe_access_exit(irq);
    }
}

/*
 * Calibration_LSI: one measurement. Waits for the running capture to end and discards it, starts a
 * new one, clears the overflow count at the next 32 kHz edge, and waits for the capture to end.
 */
static void wch_rtc_cal_measure(void)
{
    uint32_t irq;
    uint32_t cnt_32k;

    while (!(R8_OSC_CAL_CTRL & RB_OSC_CNT_HALT));

    wch_rtc_cal_start(true);

    irq = wch_rtc_irq_off();
    while (R8_OSC_CAL_CTRL & RB_OSC_CNT_HALT);
    cnt_32k = wch_rtc_get_cycles();
    while (wch_rtc_get_cycles() == cnt_32k);
    R16_OSC_CAL_CNT |= RB_OSC_CAL_OV_CLR;
    wch_rtc_irq_on(irq);

    while (!(R8_OSC_CAL_CTRL & RB_OSC_CNT_HALT));
}

// Calibration_LSI(Level_64). Variable names and arithmetic are WCH's.
static void wch_rtc_calibrate(void)
{
    uint32_t i;
    int32_t cnt_offset;
    uint8_t retry = 0;
    int32_t freq_sys = (int32_t)SystemCoreClock;
    uint32_t irq;

    irq = safe_access_enter();
    R8_CK32K_CONFIG &= ~RB_CLK_OSC32K_FILT;
    R8_CK32K_CONFIG |= RB_CLK_OSC32K_FILT;
    safe_access_exit(irq);
    irq = safe_access_enter();
    R8_XT32K_TUNE &= ~3;
    R8_XT32K_TUNE |= 1;
    safe_access_exit(irq);

    // coarse
    irq = safe_access_enter();
    R8_OSC_CAL_CTRL &= ~RB_OSC_CNT_TOTAL;
    R8_OSC_CAL_CTRL |= WCH_RTC_CAL_COARSE;
    safe_access_exit(irq);

    while (1)
    {
        wch_rtc_cal_start(false);
        wch_rtc_cal_measure();

        i = R16_OSC_CAL_CNT;
        cnt_offset = (i & 0x3FFF) + R8_OSC_CAL_OV_CNT * 0x3FFF - 2000 * (freq_sys / 1000) / WCH_RTC_CAB_LSIFQ;

        if (((cnt_offset > -37 * (freq_sys / 1000) / WCH_RTC_CAB_LSIFQ) && (cnt_offset < 37 * (freq_sys / 1000) / WCH_RTC_CAB_LSIFQ)) || retry > 2)
        {
            if (retry)
            {
                break;
            }
        }

        retry++;
        cnt_offset = (cnt_offset > 0) ? (((cnt_offset * 2) / (74 * (freq_sys / 1000) / 60000)) + 1) / 2 : (((cnt_offset * 2) / (74 * (freq_sys / 1000) / 60000)) - 1) / 2;

        irq = safe_access_enter();
        R16_INT32K_TUNE += cnt_offset;
        safe_access_exit(irq);
    }

    // fine: wch_rtc_cal_measure() discards the first capture with the new setting
    irq = safe_access_enter();
    R8_OSC_CAL_CTRL &= ~RB_OSC_CNT_TOTAL;
    R8_OSC_CAL_CTRL |= WCH_RTC_CAL_LEVEL;
    safe_access_exit(irq);

    while ((R8_OSC_CAL_CTRL & RB_OSC_CNT_TOTAL) != WCH_RTC_CAL_LEVEL)
    {
        irq = safe_access_enter();
        R8_OSC_CAL_CTRL |= WCH_RTC_CAL_LEVEL;
        safe_access_exit(irq);
    }

    wch_rtc_cal_start(true);
    wch_rtc_cal_measure();

    irq = safe_access_enter();
    R8_OSC_CAL_CTRL &= ~RB_OSC_CNT_EN;
    safe_access_exit(irq);

    i = R16_OSC_CAL_CNT;
    cnt_offset = (i & 0x3FFF) + R8_OSC_CAL_OV_CNT * 0x3FFF - 4000 * (1 << WCH_RTC_CAL_LEVEL) * (freq_sys / 1000000) / 256 * 1000 / (WCH_RTC_CAB_LSIFQ / 256);
    cnt_offset = (cnt_offset > 0) ? ((((cnt_offset * 2 * (100)) / (1366 * ((1 << WCH_RTC_CAL_LEVEL) / 8) * (freq_sys / 1000) / 60000)) + 1) / 2) << 5 : ((((cnt_offset * 2 * (100)) / (1366 * ((1 << WCH_RTC_CAL_LEVEL) / 8) * (freq_sys / 1000) / 60000)) - 1) / 2) << 5;

    irq = safe_access_enter();
    R16_INT32K_TUNE += cnt_offset;
    safe_access_exit(irq);
}

wch_rtc_err_t wch_rtc_autotune(void)
{
    uint32_t cycles;

    if (wch_rtc_get_source() == WCH_RTC_SRC_LSE)
    {
        return WCH_RTC_ERR_SOURCE;
    }

    if ((R8_CK32K_CONFIG & RB_CLK_INT32K_PON) == 0 || wch_rtc_wait_edge(WCH_RTC_EDGE_US, &cycles) != true)
    {
        return WCH_RTC_ERR_STOPPED;
    }

    wch_rtc_calibrate();

    return WCH_RTC_OK;
}

wch_rtc_err_t wch_rtc_init(void)
{
    uint32_t irq;
    uint32_t cycles;
    uint8_t cfg;

    irq = safe_access_enter();
    R8_CK32K_CONFIG &= ~(RB_CLK_OSC32K_XT | RB_CLK_XT32K_PON);
    safe_access_exit(irq);
    irq = safe_access_enter();
    R8_CK32K_CONFIG |= RB_CLK_INT32K_PON;
    safe_access_exit(irq);

    cfg = R8_CK32K_CONFIG & (RB_CLK_OSC32K_XT | RB_CLK_XT32K_PON | RB_CLK_INT32K_PON);

    if (cfg != RB_CLK_INT32K_PON)
    {
        return WCH_RTC_ERR;
    }

    if (wch_rtc_wait_edge(WCH_RTC_START_US, &cycles) != true)
    {
        return WCH_RTC_ERR_STOPPED;
    }

    return wch_rtc_autotune();
}

wch_rtc_err_t wch_rtc_init_ext(wch_rtc_load_t load_c, wch_rtc_drive_t drive_i)
{
    uint8_t saved_cfg = R8_CK32K_CONFIG;
    uint8_t saved_tune = R8_XT32K_TUNE;
    uint32_t irq;
    uint32_t steps = (WCH_RTC_LSE_TIMEOUT_MS + WCH_RTC_LSE_STEP_MS - 1) / WCH_RTC_LSE_STEP_MS;

    if ((uint32_t)load_c > WCH_RTC_LOAD_27PF || (uint32_t)drive_i > WCH_RTC_DRIVE_200)
    {
        return WCH_RTC_ERR_PARAM;
    }

    irq = safe_access_enter();
    R8_CK32K_CONFIG |= RB_CLK_XT32K_PON;
    safe_access_exit(irq);
    irq = safe_access_enter();
    R8_XT32K_TUNE = (R8_XT32K_TUNE & 0xfc) | (uint8_t)drive_i;     // WCH: 0x03 (200 %)
    safe_access_exit(irq);
    irq = safe_access_enter();
    R8_XT32K_TUNE = (R8_XT32K_TUNE & 0x0f) | (uint8_t)(load_c << 4);   // LSECFG_Capacitance
    safe_access_exit(irq);

    delay_ms(10);

    irq = safe_access_enter();
    R8_CK32K_CONFIG |= RB_CLK_OSC32K_XT;
    safe_access_exit(irq);

    while (steps-- > 0)
    {
        uint32_t start = systick_now();
        uint32_t hz = wch_rtc_measure_hz();

        if (wch_rtc_lse_ok(hz) == true)
        {
            irq = safe_access_enter();
            R8_CK32K_CONFIG &= ~RB_CLK_INT32K_PON;     // RC off
            safe_access_exit(irq);

            return WCH_RTC_OK;
        }

        // wait out the step: the measurement returns early if the RTC does not count
        while ((uint32_t)(systick_now() - start) < WCH_RTC_LSE_STEP_MS * (SystemCoreClock / 1000u))
        {
        }
    }

    // no crystal: restore the configuration
    irq = safe_access_enter();
    R8_XT32K_TUNE = saved_tune;
    safe_access_exit(irq);
    irq = safe_access_enter();
    R8_CK32K_CONFIG = saved_cfg;
    safe_access_exit(irq);

    return WCH_RTC_ERR_LSE;
}

wch_rtc_err_t wch_rtc_init_lse_or_lsi(wch_rtc_load_t load_c, wch_rtc_drive_t drive_i)
{
    wch_rtc_err_t err = wch_rtc_init_ext(load_c, drive_i);

    return err == WCH_RTC_ERR_LSE ? wch_rtc_init() : err;
}
