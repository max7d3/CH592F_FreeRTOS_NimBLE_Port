/*
 * ch592_port.c: start-up of NimBLE on FreeRTOS, the contract checks, the periodic calibration, the
 * statistics and the fatal-error reset. API: include/ch592_port.h.
 */

#include "ch592_port.h"

#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "syscfg/syscfg.h"
#include "system_ch592.h"
#include "nimble/nimble_port.h"
#include "nimble/ble.h"
#include "os/os_cputime.h"
#include "controller/ble_hw.h"
#include "controller/ble_ll.h"
#include "controller/ble_phy.h"
#include "ble_phy_ch592.h"
#include "radio_wch.h"
#include "hal/hal_timer.h"
#include "hal_timer_ch592.h"
#include "wch_rtc.h"

#define CH592_PORT_STACK_FILL       0xA5A5A5A5u
#define CH592_PORT_LF_TOL_PPM       1000u           // the rate check's tolerance on the crystal
#define CH592_PORT_LSI_TOL_PPM      5000u           // on the LSI: up to 1330 ppm off after boot
#define CH592_PORT_LF_MEASURE_MS    100u
#define CH592_PORT_STACK_KEEP       16u             // words left alone below sp when pre-filling

typedef enum
{
    CH592_PORT_STATE_NONE = 0,
    CH592_PORT_STATE_INIT = 1,
    CH592_PORT_STATE_STARTED = 2,

}ch592_port_state_t;

extern uint32_t _susrstack[], _eusrstack[];

_Static_assert(CH592_PORT_STACK_FILL == SYSTEM_STACK_FILL, "the overlay refill must leave the stack fill (system_ch592.h)");
_Static_assert(SystemCoreClock == CH592_PORT_SYSCLK_HZ, "the core clock the radio margins were measured at");

static const ch592_port_cfg_t *s_cfg;
static ch592_port_state_t s_state;
static uint32_t s_lf_cycles;        // RTC cycles in the rate check (CH592_PORT_LF_MEASURE_MS)

// the periodic calibration (ch592_port_cal)
static struct ble_npl_callout s_cal_co;
static uint32_t s_cals;
static TickType_t s_cal_at;         // time of the last calibration
static int32_t s_cal_temp;          // chip temperature at the last calibration, 0.01 degC
static bool s_lsi;                  // the RTC runs on the LSI

// the NimBLE task: link layer and host
static StaticTask_t s_ble_tcb;
static StackType_t s_ble_stack[CH592_PORT_BLE_STACK_WORDS];
static TaskHandle_t s_ble_task;

// ---- contract checks ----

// RTC cycles in CH592_PORT_LF_MEASURE_MS of SysTick, from an RTC edge; 0 if the RTC stands still
static uint32_t ch592_port_lf_measure(void)
{
    uint32_t span = SystemCoreClock / 1000u * CH592_PORT_LF_MEASURE_MS;
    uint32_t c0 = wch_rtc_get_cycles();
    uint32_t c1;
    uint32_t t0 = systick_now();

    while ((c1 = wch_rtc_get_cycles()) == c0)
    {
        if ((uint32_t)(systick_now() - t0) > SystemCoreClock / 100u)
        {
            return 0;
        }
    }

    t0 = systick_now();

    while ((uint32_t)(systick_now() - t0) < span)
    {
    }

    c0 = wch_rtc_get_cycles();

    return c0 >= c1 ? c0 - c1 : c0 + WCH_RTC_WRAP - c1;
}

static ch592_port_err_t ch592_port_check(const ch592_port_cfg_t *cfg)
{
    uint32_t ctlr = SysTick->CTLR;
    uint32_t expect;
    uint32_t got;
    uint32_t tol;

    if (cfg == NULL)
    {
        return CH592_PORT_ERR_PARAM;
    }

    if (cfg->lf_hz != MYNEWT_VAL(OS_CPUTIME_FREQ) || cfg->lf_hz != 32768u)
    {
        return CH592_PORT_ERR_LF_HZ;
    }

    if (s_lsi == false && cfg->lf_ppm > MYNEWT_VAL(BLE_LL_SCA))
    {
        return CH592_PORT_ERR_LF_PPM;
    }

    // counting (STE), core clock (STCLK), no reload (STRE), counting up (MODE = 0)
    if ((ctlr & (SysTick_CTLR_STE | SysTick_CTLR_STCLK | SysTick_CTLR_STRE | SysTick_CTLR_MODE)) != (SysTick_CTLR_STE | SysTick_CTLR_STCLK))
    {
        return CH592_PORT_ERR_SYSTICK;
    }

    if (PFIC->VTFIDR[3] != 0 && PFIC->VTFIDR[3] != BLEB_IRQn)
    {
        return CH592_PORT_ERR_VTF;
    }

    // 64-bit: lf_hz / 1000 first would round 32.768 down to 32 cycles per ms, 2.4 % off
    expect = (uint32_t)((uint64_t)cfg->lf_hz * CH592_PORT_LF_MEASURE_MS / 1000u);
    // + 1: edge quantisation
    tol = expect * (s_lsi == true ? CH592_PORT_LSI_TOL_PPM : CH592_PORT_LF_TOL_PPM) / 1000000u + 1u;
    got = ch592_port_lf_measure();
    s_lf_cycles = got;

    if (got + tol < expect || got > expect + tol)
    {
        return CH592_PORT_ERR_LF_RATE;
    }

    return CH592_PORT_OK;
}

// Fills the interrupt stack below main()'s current frame, for the peak in ch592_port_get_stats()
static void ch592_port_fill_isr_stack(void)
{
    uint32_t *sp;

    __asm__ volatile("mv %0, sp" : "=r"(sp));

    for (uint32_t *w = _susrstack; w < sp - CH592_PORT_STACK_KEEP; w++)
    {
        *w = CH592_PORT_STACK_FILL;
    }
}

// ---- the periodic calibration ----

// The chip's temperature, 0.01 degC. Average of 4 readings: one has +-1 degC of ADC noise.
static int32_t ch592_port_temp(void)
{
    int32_t sum = 0;

    for (int i = 0; i < 4; i++)
    {
        sum += s_cfg->temperature(s_cfg->ctx);
    }

    return sum / 4;
}

/*
 * Event of s_cal_co, on the NimBLE task: the radio's tuning, then the LSI if the RTC runs on it, as
 * WCH's HAL_ProcessEvent. When it is due: ch592_port.h. Both parts busy-wait (6.4 and 4.2 ms) and
 * the LSI's part keeps the interrupts off for up to 65 us at a time, so they need an idle radio and
 * no NimBLE timer due within that time; otherwise again 1 s later.
 */
static void ch592_port_cal(struct ble_npl_event *ev)
{
    bool use_temp = s_lsi == true && s_cfg->temperature != NULL;
    uint32_t ms = use_temp == true ? CH592_PORT_LSI_CHECK_MS : CH592_PORT_LSI_CAL_MS;
    TickType_t now = xTaskGetTickCount();
    int32_t temp = use_temp == true ? ch592_port_temp() : 0;
    int32_t dt = temp - s_cal_temp;
    uint32_t need = ble_npl_time_ms_to_ticks32(s_lsi == true ? CH592_PORT_LSI_GAP_MS : CH592_PORT_CAL_GAP_MS);
    uint32_t head;
    uint32_t ctx;
    int has_head;
    int32_t gap;

    (void)ev;

    /*
     * Not due by time or temperature. The 1000 ms of tolerance: the callout counts the 32 kHz
     * clock, the tick the main clock, and a callout slightly early would wait one more period.
     */
    if (s_cals != 0 && now - s_cal_at < pdMS_TO_TICKS(CH592_PORT_LSI_CAL_MS - 1000u) &&
        dt < CH592_PORT_LSI_DT_CENTI && dt > -CH592_PORT_LSI_DT_CENTI)
    {
        (void)ble_npl_callout_reset(&s_cal_co, ble_npl_time_ms_to_ticks32(ms));
        return;
    }

    ctx = ble_npl_hw_enter_critical();
    has_head = hal_timer_ch592_next(&head);
    gap = (int32_t)(head - hal_timer_read(0));
    ble_npl_hw_exit_critical(ctx);

    if (ble_phy_ch592_busy() == 0 && (has_head == 0 || gap >= (int32_t)need))
    {
        ble_phy_ch592_calibrate();

        if (s_lsi == false || wch_rtc_autotune() == WCH_RTC_OK)
        {
            s_cals++;
            s_cal_at = now;
            s_cal_temp = temp;
        }
    }
    else
    {
        ms = 1000u;
    }

    (void)ble_npl_callout_reset(&s_cal_co, ble_npl_time_ms_to_ticks32(ms));
}

/*
 * NimBLE's window widening uses BLE_LL_SCA, fixed at build time to the crystal's accuracy. While
 * the RTC runs on the LSI, this adds the difference to CH592_PORT_LSI_PPM (tools/port.toml: --wrap).
 */
uint32_t __real_ble_ll_utils_calc_window_widening(uint32_t anchor_point, uint32_t last_anchor_point, uint8_t central_sca);

uint32_t __wrap_ble_ll_utils_calc_window_widening(uint32_t anchor_point, uint32_t last_anchor_point, uint8_t central_sca)
{
    uint32_t us = __real_ble_ll_utils_calc_window_widening(anchor_point, last_anchor_point, central_sca);
    int32_t ticks = (int32_t)(anchor_point - last_anchor_point);

    if (s_lsi == true && ticks > 0)
    {
        us += os_cputime_ticks_to_usecs((uint32_t)ticks) / 1000u * (CH592_PORT_LSI_PPM - MYNEWT_VAL(BLE_LL_SCA)) / 1000u;
    }

    return us;
}

// ---- the NimBLE task ----

/*
 * Replaces NimBLE's ble_ll_task(): link layer and host on one task (nimble_npl_os.h). The TX power,
 * which ble_ll_task() sets first, is set by the host's HCI Reset at its start (ble_ll_reset).
 */
static void ch592_port_ble_main(void *arg)
{
    (void)arg;

    ble_phy_init();

    /*
     * From here on only interrupts use the interrupt stack. Fill it again, so that the peak in
     * ch592_port_get_stats() leaves out main(). Every interrupt off: a handler would run on it.
     */
    {
        uint32_t sr;

        __asm__ volatile("csrrc %0, 0x800, %1" : "=r"(sr) : "r"(0x88u) : "memory");

        for (uint32_t *w = _susrstack; w < _eusrstack; w++)
        {
            *w = CH592_PORT_STACK_FILL;
        }

        __asm__ volatile("csrs 0x800, %0" : : "r"(sr & 0x88u) : "memory");
    }

    // the AES self-test again, after ble_phy_init(); the radio is idle until the host has synced
    ble_hw_ch592_aes_selftest();

    ble_npl_ch592_run(&g_ble_ll_data.ll_evq, nimble_port_get_dflt_eventq());
}

// ---- public ----

ch592_port_err_t ch592_port_init(const ch592_port_cfg_t *cfg)
{
    ch592_port_err_t err;

    if (s_state != CH592_PORT_STATE_NONE)
    {
        return CH592_PORT_ERR_STATE;
    }

    s_lsi = wch_rtc_get_source() == WCH_RTC_SRC_LSI;
    err = ch592_port_check(cfg);

    if (err != CH592_PORT_OK)
    {
        return err;
    }

    ch592_port_fill_isr_stack();

    s_cfg = cfg;

    if (cfg->public_addr != NULL)
    {
        ble_hw_ch592_set_public_addr(cfg->public_addr);
    }

    // memory pools, link layer (seeds the random numbers), transport, host, hal_timer
    nimble_port_init();

    ble_npl_callout_init(&s_cal_co, nimble_port_get_dflt_eventq(), ch592_port_cal, NULL);
    (void)ble_npl_callout_reset(&s_cal_co, ble_npl_time_ms_to_ticks32(s_lsi == true ? CH592_PORT_LSI_FIRST_MS : CH592_PORT_LSI_CAL_MS));

    s_state = CH592_PORT_STATE_INIT;

    return CH592_PORT_OK;
}

ch592_port_err_t ch592_port_start(void)
{
    if (s_state != CH592_PORT_STATE_INIT)
    {
        return CH592_PORT_ERR_STATE;
    }

    s_ble_task = xTaskCreateStatic(ch592_port_ble_main, "ble", CH592_PORT_BLE_STACK_WORDS, NULL, CH592_PORT_BLE_PRIO, s_ble_stack, &s_ble_tcb);

    s_state = CH592_PORT_STATE_STARTED;

    return CH592_PORT_OK;
}

TaskHandle_t ch592_port_get_ble_task(void)
{
    return s_ble_task;
}

const ch592_port_cfg_t *ch592_port_get_cfg(void)
{
    return s_cfg;
}

void ch592_port_get_stats(ch592_port_stats_t *stats)
{
    const uint32_t *w = _susrstack;

    memset(stats, 0, sizeof(*stats));
    stats->lf_cycles = s_lf_cycles;
    stats->cals = s_cals;

#if (configPORT_CRITICAL_STATS == 1)
    stats->crit_max_x10 = ulPortCriticalMaxCycles * 10u / (SystemCoreClock / 1000000u);
    stats->tick_max_x10 = ulPortTickMaxCycles * 10u / (SystemCoreClock / 1000000u);
#endif

    if (s_ble_task != NULL)
    {
        stats->ble_stack_free = (uint16_t)uxTaskGetStackHighWaterMark(s_ble_task);
    }

    while (w < _eusrstack && *w == CH592_PORT_STACK_FILL)
    {
        w++;
    }

    stats->isr_stack_size = (uint32_t)((uint8_t *)_eusrstack - (uint8_t *)_susrstack);
    stats->isr_stack_used = (uint32_t)((const uint8_t *)_eusrstack - (const uint8_t *)w);
}

void ch592_port_reset_timing(void)
{
#if (configPORT_CRITICAL_STATS == 1)
    ulPortCriticalMaxCycles = 0;
    ulPortTickMaxCycles = 0;
#endif
}

// ---- panic ----

void ch592_port_lf_stopped(void)
{
    ch592_port_panic("lf", NULL, 0, 0);
}

void ch592_port_panic(const char *name, const uint32_t *words, int nwords, uint32_t led_mask)
{
    (void)name;
    (void)words;
    (void)nwords;
    (void)led_mask;

    __asm__ volatile("csrc 0x800, %0" : : "r"(0x88u));
    PFIC->IRER[0] = 0xFFFFFFFFu;
    PFIC->IRER[1] = 0xFFFFFFFFu;

    if (g_wch_radio_inited)
    {
        wch_hw_shut();
    }

    system_reset();
}
