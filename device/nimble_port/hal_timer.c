/*
 * hal_timer.c: Mynewt's hal_timer API on the CH592 RTC (the source of os_cputime).
 *
 * - The RTC counts 32 kHz ticks in R32_RTC_CNT_32K (CNT_2S << 16 | CNT_32K) and wraps once a day,
 *   at 0xA8C00000. NimBLE needs a counter that wraps at 2^32: each read adds an offset that grows
 *   by 0xA8C00000 at every RTC wrap. The counter must be read at least once a day.
 * - The compare (R32_RTC_TRIG) is an exact match. A target that is already due, or passes while it
 *   is written, is handled by pending the RTC interrupt in software.
 * - The application starts the 32 kHz clock (wch_rtc.h) before ch592_port_init().
 * - RTC_IRQn is at 0x80: kernel aware (callouts post events), and the same priority as the LLE
 *   interrupt, so the two never preempt each other. ble_phy.c relies on that.
 * - There is one hardware timer; timer_num is ignored.
 */
#include <errno.h>
#include <stdint.h>
#include "os/os.h"
#include "hal/hal_timer.h"
#include "system_ch592.h"
#include "hal_timer_ch592.h"
#include "ch592_place.h"
#include "wch_rtc.h"

struct hal_timer_ch592_stats g_hal_timer_ch592_stats;

#define RTC_WRAP        WCH_RTC_WRAP
#define RTC_IRQ_PRIO    0x80            /* same as the LLE IRQ: no mutual preemption */

static TAILQ_HEAD(hal_timer_qhead, hal_timer) s_q = TAILQ_HEAD_INITIALIZER(s_q);
static uint32_t s_offset;
static uint32_t s_last_raw;
static uint8_t s_inited;

/*
 * Placement: hal_timer_read(), the entry of the RTC interrupt and the protected writes (a window of
 * ~16 cycles) are in RAM. The queue and the compare are in flash (CH592_T1_FN, ch592_place.h): the
 * scheduler's timer fires 240 us before an event (XCVR_TX_SCHED_DELAY_USECS), and the PHY needs
 * 60-70 us of them. They hold interrupts off and share the LLE's priority, so slower code here
 * delays the RX-done interrupt.
 */

/* ---- protected-register writes ---- */
CH592_RAM_FN static void
safe_write32(volatile uint32_t *reg, uint32_t v)
{
    uint32_t irq = safe_access_enter();
    *reg = v;
    safe_access_exit(irq);
}

CH592_RAM_FN static void
safe_write8(volatile uint8_t *reg, uint8_t v)
{
    uint32_t irq = safe_access_enter();
    *reg = v;
    safe_access_exit(irq);
}

static inline uint32_t
rtc_raw(void)
{
    return wch_rtc_get_cycles();
}

__HIGH_CODE uint32_t
hal_timer_read(int timer_num)
{
    uint32_t sr, raw, v;
    (void)timer_num;

    sr = ble_npl_hw_enter_critical();
    raw = rtc_raw();
    if (raw < s_last_raw) {
        s_offset += RTC_WRAP;
    }
    s_last_raw = raw;
    v = raw + s_offset;
    ble_npl_hw_exit_critical(sr);
    return v;
}

CH592_T1_FN static void
rtc_pend(void)
{
    PFIC_SetPendingIRQ(RTC_IRQn);
}

/* Arms the compare for the extended tick `target`. Call with interrupts off. */
CH592_T1_FN static void
rtc_arm(uint32_t target)
{
    int32_t d = (int32_t)(target - hal_timer_read(0));
    uint64_t raw_target;

    if (d <= 2) {
        rtc_pend();
        return;
    }

    raw_target = (uint64_t)s_last_raw + (uint32_t)d;
    while (raw_target >= RTC_WRAP) {
        raw_target -= RTC_WRAP;
    }
    safe_write32(&R32_RTC_TRIG, (uint32_t)raw_target);

    /* passed during the write: the exact match missed it */
    if ((int32_t)(target - hal_timer_read(0)) <= 1) {
        rtc_pend();
    }
}

CH592_T1_FN static void
process_queue(void)
{
    struct hal_timer *t;
    uint32_t sr;

    for (;;) {
        sr = ble_npl_hw_enter_critical();
        t = TAILQ_FIRST(&s_q);
        if (!t) {
            ble_npl_hw_exit_critical(sr);
            return;
        }
        if ((int32_t)(t->expiry - hal_timer_read(0)) > 0) {
            rtc_arm(t->expiry);
            ble_npl_hw_exit_critical(sr);
            return;
        }
        TAILQ_REMOVE(&s_q, t, link);
        t->link.tqe_prev = NULL;
        {
            uint32_t late = hal_timer_read(0) - t->expiry;
            g_hal_timer_ch592_stats.cb_count++;
            if (late > g_hal_timer_ch592_stats.cb_late_max) {
                g_hal_timer_ch592_stats.cb_late_max = late;
            }
        }
        ble_npl_hw_exit_critical(sr);

        t->cb_func(t->cb_arg);
    }
}

__HIGH_CODE __INTERRUPT void
RTC_IRQHandler(void)
{
    R8_RTC_FLAG_CTRL = RB_RTC_TMR_CLR | RB_RTC_TRIG_CLR;
    g_hal_timer_ch592_stats.isr_count++;
    process_queue();
}

/*
 * For ch592_sleep.c. The sleep's own wake-up is a timer in this queue, because every RTC interrupt
 * arms the compare for the queue's head again.
 */
int
hal_timer_ch592_next(uint32_t *expiry)
{
    struct hal_timer *t = TAILQ_FIRST(&s_q);

    if (t == NULL) {
        return 0;
    }
    *expiry = t->expiry;
    return 1;
}

int
hal_timer_init(int timer_num, void *cfg)
{
    (void)timer_num;
    (void)cfg;

    if (s_inited) {
        return 0;
    }
    s_inited = 1;

    (void)hal_timer_read(0);
    R8_RTC_FLAG_CTRL = RB_RTC_TMR_CLR | RB_RTC_TRIG_CLR;
    /* trigger mode on; TMR_MODE and IGNORE_B0 stay, the LOAD bits are never written */
    safe_write8(&R8_RTC_MODE_CTRL,
                (uint8_t)((R8_RTC_MODE_CTRL & (RB_RTC_TMR_MODE | RB_RTC_IGNORE_B0)) | RB_RTC_TRIG_EN));
    PFIC->IPRIOR[RTC_IRQn] = RTC_IRQ_PRIO;
    PFIC_EnableIRQ(RTC_IRQn);
    return 0;
}

int
hal_timer_deinit(int timer_num)
{
    (void)timer_num;
    return 0;
}

int
hal_timer_config(int timer_num, uint32_t freq_hz)
{
    (void)timer_num;
    if (freq_hz != 32768) {
        return EINVAL;
    }
    return hal_timer_init(timer_num, NULL);
}

uint32_t
hal_timer_get_resolution(int timer_num)
{
    (void)timer_num;
    return 1000000000u / 32768u;    /* ns */
}

int
hal_timer_delay(int timer_num, uint32_t ticks)
{
    uint32_t start = hal_timer_read(timer_num);
    while ((uint32_t)(hal_timer_read(timer_num) - start) < ticks) {
    }
    return 0;
}

int
hal_timer_set_cb(int timer_num, struct hal_timer *tmr, hal_timer_cb cb_func, void *arg)
{
    (void)timer_num;
    tmr->bsp_timer = NULL;
    tmr->cb_func = cb_func;
    tmr->cb_arg = arg;
    tmr->link.tqe_prev = NULL;
    return 0;
}

CH592_T1_FN int
hal_timer_start_at(struct hal_timer *tmr, uint32_t tick)
{
    struct hal_timer *e;
    uint32_t sr;

    if (!tmr || tmr->link.tqe_prev != NULL || !tmr->cb_func) {
        return EINVAL;
    }

    sr = ble_npl_hw_enter_critical();
    tmr->expiry = tick;
    TAILQ_FOREACH(e, &s_q, link) {
        if ((int32_t)(e->expiry - tick) > 0) {
            break;
        }
    }
    if (e) {
        TAILQ_INSERT_BEFORE(e, tmr, link);
    } else {
        TAILQ_INSERT_TAIL(&s_q, tmr, link);
    }
    if (TAILQ_FIRST(&s_q) == tmr) {
        rtc_arm(tick);
    }
    ble_npl_hw_exit_critical(sr);
    return 0;
}

int
hal_timer_start(struct hal_timer *tmr, uint32_t ticks)
{
    return hal_timer_start_at(tmr, hal_timer_read(0) + ticks);
}

CH592_T1_FN int
hal_timer_stop(struct hal_timer *tmr)
{
    uint32_t sr;
    int was_head;

    if (!tmr) {
        return EINVAL;
    }

    sr = ble_npl_hw_enter_critical();
    if (tmr->link.tqe_prev != NULL) {
        was_head = (TAILQ_FIRST(&s_q) == tmr);
        TAILQ_REMOVE(&s_q, tmr, link);
        tmr->link.tqe_prev = NULL;
        if (was_head && TAILQ_FIRST(&s_q)) {
            rtc_arm(TAILQ_FIRST(&s_q)->expiry);
        }
    }
    ble_npl_hw_exit_critical(sr);
    return 0;
}
