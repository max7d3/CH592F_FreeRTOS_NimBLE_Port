/*
 * ch592_sleep.c: FreeRTOS's tickless idle on the RTC, and the chip's Sleep mode between radio
 * events (ch592_port.h, CH592_PORT_SLEEP 2 and 3).
 *
 * The idle task calls ch592_port_sleep() with the scheduler suspended, when no task is due for at
 * least 2 ticks:
 *   1. Radio in an event: a plain WFI, the tick keeps running.
 *   2. Every interrupt off. Return if a task is ready, a tick or a link-layer event is pending, or
 *      the radio is busy.
 *   3. The tick (TMR3) stops. The wake-up is the FreeRTOS timeout (at most SLEEP_MAX_MS) or the
 *      head of the hal_timer queue (link layer, callouts), whichever is earlier.
 *   4. Sleep mode (level 3) if the wake-up, set SLEEP_WAKE_TICKS early, is at least
 *      WCH_PWR_MIN_TICKS away and no enabled interrupt is pending. Otherwise WFI: the clocks run
 *      on, and the wake-up is not set early.
 *   5. After Sleep mode: SysTick, the HSE's current, the BB and the LLE are restored.
 *   6. The time asleep, from the RTC (Sleep mode) or SysTick (WFI), goes into FreeRTOS's tick
 *      count; the part below one tick is kept for the next sleep, so the count does not drift.
 *
 * vPortWaitForInterrupt() (portASM.S) turns the interrupts on right before the wfi, because the
 * QingKe core does not leave WFI on a pending interrupt while mstatus.MIE is off. An interrupt
 * between the checks and the wfi skips the wfi, so the task it made ready runs at once.
 */

#include "ch592_port.h"

#if (CH592_PORT_SLEEP >= 2)

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "system_ch592.h"
#include "hal/hal_timer.h"
#include "hal_timer_ch592.h"
#include "controller/ble_ll.h"
#include "nimble/nimble_npl.h"
#include "ble_phy_ch592.h"
#include "wch_pwr.h"

#define SLEEP_MAX_MS        2000u                                   // the longest sleep
#define SLEEP_TICK_CYCLES   (SystemCoreClock / configTICK_RATE_HZ)  // TMR3's period (port.c)
#define SLEEP_SCTLR_DEEP    (1u << 2)                               // PFIC_SCTLR SLEEPDEEP

/*
 * RTC ticks from the wake-up event to the next timer: WCH's 52 + 8 (1.83 ms). The core runs
 * ~1.5 ms after the event. With 52, 2 ticks (61 us) are left after the radio's restore, and small
 * timing differences between builds make it miss connection events.
 */
#define SLEEP_WAKE_TICKS    (WCH_PWR_WAKE_TICKS + 8)

_Static_assert(configTICK_RATE_HZ == 1000, "SLEEP_MAX_MS counts FreeRTOS ticks as ms");

static ch592_port_sleep_stats_t s_st = { .margin_min = INT32_MAX };
static uint32_t s_carry;            // core cycles of real time not yet in FreeRTOS's tick count
static uint8_t s_inited;
static struct hal_timer s_wake_tmr; // the wake-up, in NimBLE's timer queue
static volatile uint8_t s_in_sleep; // from arming the wake-up to the end of the sleep

/*
 * The wake-up's timer, on the RTC interrupt. While the sleep is on, it fires again every 5 ticks
 * (153 us): with the tick stopped, nothing else is sure to end a wfi that starts after this
 * interrupt. vPortWaitForInterrupt() skips that wfi, but this is not verified on hardware.
 * More than 2 ticks: rtc_arm() pends the interrupt at once up to there, an interrupt storm.
 */
static void sleep_wake_cb(void *arg)
{
    (void)arg;

    if (s_in_sleep != 0)
    {
        (void)hal_timer_start_at(&s_wake_tmr, hal_timer_read(0) + 5u);
    }
}

// mstatus.MIE and MPIE off (gintenr, csr 0x800); returns their old state
static inline uint32_t sleep_irq_off(void)
{
    uint32_t old;

    __asm__ volatile("csrrc %0, 0x800, %1" : "=r"(old) : "r"(0x88u) : "memory");

    return old & 0x88u;
}

static inline void sleep_irq_on(uint32_t old)
{
    __asm__ volatile("csrs 0x800, %0" : : "r"(old) : "memory");
}

// RTC ticks <-> core cycles (60 MHz / 32768 Hz = 1831.05 cycles a tick)
static inline uint32_t sleep_rtc_to_cycles(uint32_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * SystemCoreClock) >> 15);
}

static inline uint32_t sleep_cycles_to_rtc(uint32_t cycles)
{
    return (uint32_t)(((uint64_t)cycles << 15) / SystemCoreClock);
}

// Waits for the next RTC step; returns the RTC count there, and SysTick at that moment in *st
static uint32_t sleep_rtc_edge(uint32_t *st)
{
    uint32_t s = systick_now();
    uint32_t t0 = hal_timer_read(0);
    uint32_t t1;

    while ((t1 = hal_timer_read(0)) == t0)
    {
        if (systick_now() - s > CH592_PORT_LF_STOP_CYCLES)
        {
            ch592_port_lf_stopped();
        }
    }

    *st = systick_now();

    return t1;
}

// An enabled interrupt is pending: no Sleep mode then
static bool sleep_irq_pending(void)
{
    return ((PFIC->IPR[0] & PFIC->ISR[0]) | (PFIC->IPR[1] & PFIC->ISR[1])) != 0;
}

// WCH's TMR3_Disable()
static inline void sleep_tick_stop(void)
{
    R8_TMR3_CTRL_MOD &= ~RB_TMR_COUNT_EN;
}

static inline void sleep_wfi(void)
{
    PFIC->SCTLR &= ~SLEEP_SCTLR_DEEP;   // wch_pwr_sleep() leaves it set
    vPortWaitForInterrupt();            // returns with every interrupt on
    (void)sleep_irq_off();
}

#if (CH592_PORT_SLEEP >= 3)
/*
 * One Sleep, from an RTC edge to the first RTC edge after the wake-up. Returns the core cycles from
 * s_start to that last edge, and SysTick there in *s_edge. SysTick stops in Sleep mode: the RTC
 * counts that part.
 */
static uint32_t sleep_deep(uint32_t wake, int has_head, uint32_t head, uint32_t s_start, uint32_t *s_edge)
{
    uint32_t s0, r0, r1;
    int32_t margin;
    uint32_t stk;

    // start at an RTC edge: the time asleep is then exact in RTC ticks
    r0 = sleep_rtc_edge(&s0);

    /*
     * Sleep mode clears SysTick's CTLR, so it is written back after the wake-up, without INIT,
     * which would zero the counter. Interrupt handlers that run at the wake-up see SysTick stopped.
     */
    stk = SysTick->CTLR & ~(uint32_t)SysTick_CTLR_INIT;

    // counted before the sleep: an interrupt at the wake-up sees it
    s_st.deep++;
    ble_phy_ch592_sleep_enter();
    wch_pwr_sleep(WCH_PWR_SLEEP_RM, vPortWaitForInterrupt);
    (void)sleep_irq_off();

    SysTick->CTLR = stk;

    // WCH's CH59x_LowPower after LowPower_Sleep: the HSE's current, then wait for an RTC step
    wch_pwr_hse_current_100();
    r1 = sleep_rtc_edge(s_edge);
    ble_phy_ch592_sleep_exit(1);

    s_st.deep_ticks += r1 - r0;

    if ((int32_t)(wake - r1) > 2)
    {
        s_st.early++;                   // another wake-up source (a pin)
    }

    if (has_head)
    {
        margin = (int32_t)(head - hal_timer_read(0));

        if (margin < s_st.margin_min)
        {
            s_st.margin_min = margin;
        }

        if (margin <= 0)
        {
            s_st.late++;
        }
    }

    return (s0 - s_start) + sleep_rtc_to_cycles(r1 - r0);
}
#endif

static volatile uint8_t s_hold;     // ch592_port_sleep_hold()

void ch592_port_sleep_hold(bool on)
{
    s_hold = on ? 1u : 0u;
}

void ch592_port_sleep(TickType_t idle_ticks)
{
    uint32_t irq;
    uint32_t c0, s0, s1, now, head, wake, cycles, total, n;
    int32_t left;
    int has_head;
    int deep = 0;

    s_st.calls++;

    // held awake, or in the first CH592_PORT_SLEEP_BOOT_HOLD_MS: the idle task spins
    if (s_hold != 0 || (CH592_PORT_SLEEP_BOOT_HOLD_MS > 0 && xTaskGetTickCount() < pdMS_TO_TICKS(CH592_PORT_SLEEP_BOOT_HOLD_MS)))
    {
        s_st.aborted++;
        return;
    }

    /*
     * The radio is in an event: WFI until the next interrupt (the radio's or the tick's), then back
     * to the idle loop, which calls again. The check masks by priority, not with MIE, because the
     * BB interrupt takes the packet's timestamp at its entry.
     */
    if (ble_phy_ch592_busy() != 0)
    {
        s_st.aborted++;
        PFIC->SCTLR &= ~SLEEP_SCTLR_DEEP;
        portDISABLE_INTERRUPTS();

        if (eTaskConfirmSleepModeStatus() != eAbortSleep)
        {
            vPortWaitForInterrupt();
        }

        portENABLE_INTERRUPTS();
        return;
    }

    irq = sleep_irq_off();

    if (s_inited == 0)
    {
        s_inited = 1;
        (void)hal_timer_set_cb(0, &s_wake_tmr, sleep_wake_cb, NULL);
#if (CH592_PORT_SLEEP >= 3)
        wch_pwr_wake_enable(RB_SLP_RTC_WAKE);       // trigger mode and RTC interrupt: hal_timer.c
#endif
    }

    // a task is ready, a tick or a link-layer event is pending, or the radio is busy: no sleep
    if (eTaskConfirmSleepModeStatus() == eAbortSleep || (R8_TMR3_INT_FLAG & RB_TMR_IF_CYC_END) != 0 ||
        ble_phy_ch592_busy() != 0 || ble_npl_eventq_is_empty(&g_ble_ll_data.ll_evq) == false)
    {
        s_st.aborted++;
        sleep_irq_on(irq);
        return;
    }

    if (idle_ticks > SLEEP_MAX_MS)
    {
        idle_ticks = SLEEP_MAX_MS;
    }

    /*
     * The position in the current tick, then the tick off. SysTick counts on from here (the restart
     * clears TMR3's count), so the two are read back to back: the time between the reads is lost at
     * every sleep (30 cycles are ~20 ppm at 46 sleeps a second).
     */
    c0 = R32_TMR3_COUNT;
    s0 = systick_now();
    sleep_tick_stop();

    if ((R8_TMR3_INT_FLAG & RB_TMR_IF_CYC_END) != 0)
    {
        // the tick ended just now: its interrupt counts it
        R8_TMR3_CTRL_MOD |= RB_TMR_COUNT_EN;
        s_st.aborted++;
        sleep_irq_on(irq);
        return;
    }

    // core cycles to FreeRTOS's timeout: from the last tick, less what its count is behind
    left = (int32_t)(idle_ticks * SLEEP_TICK_CYCLES - c0 - s_carry);
    now = hal_timer_read(0);
    has_head = hal_timer_ch592_next(&head);
    s1 = s0;
    cycles = 0;

    if (left > (int32_t)sleep_rtc_to_cycles(2))
    {
        /*
         * Rounded up, + 1 for the position of `now` in its RTC tick: the wake-up comes just after
         * the timeout. Just before it, FreeRTOS would spin through one more tick.
         */
        wake = now + sleep_cycles_to_rtc((uint32_t)left + sleep_rtc_to_cycles(1) - 1u) + 1u;

#if (CH592_PORT_SLEEP >= 3)
        {
            uint32_t w = wake;

            // the earlier of the two, less the wake-up's latency (as WCH's CH59x_LowPower)
            if (has_head && (int32_t)(head - w) < 0)
            {
                w = head;
            }

            w -= SLEEP_WAKE_TICKS;

            if ((int32_t)(w - now) >= WCH_PWR_MIN_TICKS && sleep_irq_pending() == false)
            {
                deep = 1;
                wake = w;
            }
        }
#endif

        if (deep == 0 && has_head && (int32_t)(head - wake) < 0)
        {
            wake = head;
        }

        /*
         * The wake-up is a timer in the queue, not a bare compare value: an RTC interrupt before
         * the wfi arms the compare for the queue's head again. If it is already due, the RTC
         * interrupt is pended and the sleep ends at once.
         */
        s_in_sleep = 1;
        (void)hal_timer_start_at(&s_wake_tmr, wake);

#if (CH592_PORT_SLEEP >= 3)
        if (deep)
        {
            cycles = sleep_deep(wake, has_head, head, s0, &s1);
        }
        else
#endif
        {
            uint32_t ticks;

            ble_phy_ch592_sleep_enter();
            sleep_wfi();
            ble_phy_ch592_sleep_exit(0);
            s_st.wfi++;
            ticks = hal_timer_read(0) - now;

            // SysTick runs in WFI: over 1 ms on it and no step of the RTC
            if (ticks == 0 && systick_now() - s0 > CH592_PORT_LF_STOP_CYCLES)
            {
                ch592_port_lf_stopped();
            }

            s_st.wfi_ticks += ticks;
        }

        s_in_sleep = 0;
        (void)hal_timer_stop(&s_wake_tmr);  // still queued: another wake-up source, or a re-fire
    }

    /*
     * The time gone goes into the tick count, the part below one tick into s_carry. SysTick counts
     * from s1: the start, or the wake-up's RTC edge after a Sleep. The tick restarts as in
     * prvSetupTimerInterrupt() (port.c), right before SysTick is read: time between the two is lost
     * at every sleep (1.5 us are ~70 ppm at 45 sleeps a second).
     */
    R8_TMR3_CTRL_MOD = RB_TMR_ALL_CLEAR;
    R8_TMR3_CTRL_MOD = RB_TMR_COUNT_EN;
    cycles += systick_now() - s1;
    R8_TMR3_INT_FLAG = RB_TMR_IF_CYC_END;
    total = c0 + cycles + s_carry;
    n = total / SLEEP_TICK_CYCLES;
    s_carry = total - n * SLEEP_TICK_CYCLES;

    if (n > idle_ticks)
    {
        // more than FreeRTOS allows for this sleep: the excess counts at the next one
        s_st.oversleep++;
        s_carry += (n - idle_ticks) * SLEEP_TICK_CYCLES;
        n = idle_ticks;
    }

    if (n > 0)
    {
        vTaskStepTick(n);
    }

    sleep_irq_on(irq);
}

const ch592_port_sleep_stats_t *ch592_port_get_sleep_stats(void)
{
    return &s_st;
}

#else

void ch592_port_sleep_hold(bool on)
{
    (void)on;
}

const ch592_port_sleep_stats_t *ch592_port_get_sleep_stats(void)
{
    static const ch592_port_sleep_stats_t s_none = { 0 };

    return &s_none;
}

#endif
