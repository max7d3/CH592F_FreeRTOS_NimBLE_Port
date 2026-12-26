#pragma once

/*
 * ch592_port: NimBLE on the CH592 under FreeRTOS, the part the application sees.
 *
 * Hardware:
 *   - The port owns the radio (BB, LLE, RFEND, AES; IRQ 20 and 21, VTF slot 3) and the RTC's
 *     counter, compare and interrupt (os_cputime, hal_timer.c).
 *   - The application owns the rest. It starts the 32 kHz clock (wch_rtc.h) before
 *     ch592_port_init().
 *   - Shared: SysTick must run free at the core clock (checked by ch592_port_init()), and the core
 *     clock is 60 MHz (checked at compile time).
 *
 * Sequence, from main() before the scheduler:
 *   ch592_port_init(&cfg)     check the contract, nimble_port_init(), seed the random numbers
 *   ...                       the application's GAP/GATT set-up (ble_hs_cfg, ble_gatts_add_svcs)
 *   ch592_port_start()        create the NimBLE task (static)
 *   vTaskStartScheduler()
 *
 * Task "ble", priority CH592_PORT_BLE_PRIO: NimBLE's link layer and host (nimble_npl_os.h), the
 * link layer's events first. The application's tasks and FreeRTOS's timer task go below it. Every
 * GAP/GATT callback of the application runs on it. A long callback delays the link layer: missed
 * connection events, and past the supervision timeout a lost link.
 *
 * Interrupts:
 *   BB  (20)  0x00  zero latency, VTF slot 3: never calls FreeRTOS
 *   LLE (21)  0x80  kernel aware: runs the link layer, posts events
 *   RTC (28)  0x80  kernel aware: NimBLE's timers and callouts
 * FreeRTOS's critical sections, tick and context switch hold off LLE and RTC. Keep task-level
 * critical sections short: the answer to a received packet must be armed within ~126 us of RX
 * done. ch592_port_stats_t has the longest one (with configPORT_CRITICAL_STATS 1).
 *
 * Low power: CH592_PORT_SLEEP in FreeRTOSConfig.h (ch592_sleep.c)
 *   0  none: the idle task spins
 *   1  WFI in the idle hook: the core stops between interrupts, the 1 ms tick wakes it
 *   2  tickless idle: the tick stops, WFI until the next interrupt; the RTC wakes the core for the
 *      next FreeRTOS timeout
 *   3  as 2, plus the chip's Sleep mode (wch_pwr.h) when the radio is idle and the next timer is
 *      far enough away; the default
 * In Sleep mode only the RTC runs: SysTick, TMR0..3 and the watchdog pause, and interrupts of other
 * peripherals are not served until the wake-up. Wake-up sources: the RTC compare, and what the
 * application enables (wch_pwr_wake_enable(RB_SLP_GPIO_WAKE) and a pin's interrupt).
 *
 * 32 kHz clock: the crystal (LSE), or the internal RC oscillator (LSI) calibrated to 32768 Hz.
 * ch592_port_init() reads which one runs (wch_rtc_get_source()). The port calibrates on the NimBLE
 * task:
 *   - on the crystal: the radio's tuning, every CH592_PORT_LSI_CAL_MS;
 *   - on the LSI: the radio's tuning and the LSI, first CH592_PORT_LSI_FIRST_MS after boot (the
 *     boot's calibration is ~1000 ppm off), then every CH592_PORT_LSI_CAL_MS. With
 *     cfg->temperature also when the chip is CH592_PORT_LSI_DT_CENTI away from the temperature of
 *     the last calibration, checked every CH592_PORT_LSI_CHECK_MS.
 * A calibration needs an idle radio and no NimBLE timer due within CH592_PORT_CAL_GAP_MS (LSI:
 * CH592_PORT_LSI_GAP_MS), else it is tried again 1 s later. A connection with a shorter interval
 * therefore postpones it until the interval changes or the link ends. The radio's part busy-waits
 * 6.4 ms, the LSI's 4.2 ms, with interrupts off for up to ~65 us at a time. The LSI drifts
 * ~-55 ppm per degC: a change of more than ~9 degC between two checks exceeds CH592_PORT_LSI_PPM.
 *
 * An external PA is not supported.
 */

#include <stdbool.h>
#include <stdint.h>

#include "syscfg/syscfg.h"

#include "FreeRTOS.h"
#include "task.h"

#ifndef CH592_PORT_BLE_PRIO
#define CH592_PORT_BLE_PRIO         (configMAX_PRIORITIES - 1)
#endif

/*
 * The NimBLE task's stack: 1536 B; highest measured use 1244 B. The link layer's events run from
 * the task's loop or inside a host wait (each HCI command waits for the controller), on top of the
 * host's frames, so the peak depends on the waiting host path. The application's GAP/GATT callbacks
 * run on this stack too: add what they use.
 */
#ifndef CH592_PORT_BLE_STACK_WORDS
#define CH592_PORT_BLE_STACK_WORDS  384
#endif

#define CH592_PORT_SYSCLK_HZ        60000000u   // the core clock the radio's timing margins hold at

#ifndef CH592_PORT_SLEEP
#define CH592_PORT_SLEEP            3
#endif

#ifndef CH592_PORT_LSI_CAL_MS
#define CH592_PORT_LSI_CAL_MS       120000u     // calibration period, also on the crystal
#endif
#define CH592_PORT_LSI_PPM          500u        // the LSI's assumed error; NimBLE's maximum
#define CH592_PORT_LSI_FIRST_MS     10000u      // the LSI's first calibration after boot
#define CH592_PORT_LSI_CHECK_MS     10000u      // how often cfg->temperature is read
#define CH592_PORT_LSI_DT_CENTI     300         // calibrate after this change, 0.01 degC (~165 ppm)
#define CH592_PORT_CAL_GAP_MS       8u          // free time a calibration needs: the radio's tuning
#define CH592_PORT_LSI_GAP_MS       13u         // the same with the LSI's part

typedef enum
{
    CH592_PORT_OK = 0,
    CH592_PORT_ERR_PARAM = 1,       // NULL cfg
    CH592_PORT_ERR_LF_HZ = 2,       // cfg->lf_hz is not os_cputime's 32768 Hz
    CH592_PORT_ERR_LF_PPM = 3,      // on the crystal: cfg->lf_ppm is worse than BLE_LL_SCA (syscfg.yml)
    CH592_PORT_ERR_LF_RATE = 4,     // the RTC does not count at lf_hz (crystal +-1000 ppm, LSI +-5000 ppm)
    CH592_PORT_ERR_SYSTICK = 5,     // SysTick is not free running, counting up, at the core clock
    CH592_PORT_ERR_SYSCLK = 6,      // unused: the clock is checked at compile time
    CH592_PORT_ERR_VTF = 7,         // VTF slot 3 already in use
    CH592_PORT_ERR_STATE = 8,       // called twice, or start before init

}ch592_port_err_t;

typedef struct
{
    uint32_t lf_hz;                 // the 32 kHz clock's nominal rate: must be 32768
    uint16_t lf_ppm;                // the crystal's worst case, <= BLE_LL_SCA; ignored on the LSI

    /*
     * Optional: the seed of the random number generator (rng_ch592.c). Called by
     * ch592_port_init(), before the scheduler and with interrupts off, with len = 32. Writes len
     * bytes that hold 256 bits of entropy (condition a weaker source first) and returns 0;
     * nonzero = failed, 3 calls at most.
     * NULL, or 3 failures: the seed is made from the time (SysTick and the RTC at boot) and
     * leftover RAM. It is predictable, and so are the keys made from it.
     */
    int (*entropy)(uint8_t *buf, uint32_t len, void *ctx);

    /*
     * Optional, used on the LSI only: the chip's temperature in 0.01 degC. Called on the NimBLE
     * task, 4 times in a row (averaged), every CH592_PORT_LSI_CHECK_MS. If another task uses the
     * ADC, the callback must keep the two apart. NULL: the LSI is calibrated by time alone.
     */
    int16_t (*temperature)(void *ctx);

    // public device address, LSB first (e.g. from wch_df_read_mac()); NULL: none, use a random one
    const uint8_t *public_addr;

    void *ctx;                      // passed to every callback

}ch592_port_cfg_t;

typedef struct
{
    // the first two: 0 unless configPORT_CRITICAL_STATS is 1
    uint32_t crit_max_x10;          // longest FreeRTOS critical section at task level, 0.1 us
    uint32_t tick_max_x10;          // longest FreeRTOS tick handler, 0.1 us
    uint16_t ble_stack_free;        // words of the "ble" task's stack never used
    uint16_t pad;
    uint32_t isr_stack_used;        // peak bytes used by interrupts (main() not counted)
    uint32_t isr_stack_size;
    uint32_t lf_cycles;             // RTC cycles in the start-up rate check, 100 ms (nominal 3277)
    uint32_t cals;                  // periodic calibrations since boot

}ch592_port_stats_t;

// The sleep's counters (CH592_PORT_SLEEP 2 and 3). RTC ticks: 32768 a second.
typedef struct
{
    uint32_t calls;                 // ch592_port_sleep() calls
    uint32_t aborted;               // calls without a sleep: held, radio busy, or work pending
    uint32_t wfi;                   // sleeps in WFI (level 3: too short for Sleep mode)
    uint32_t deep;                  // sleeps in Sleep mode (level 3)
    uint32_t wfi_ticks;             // RTC ticks in WFI
    uint32_t deep_ticks;            // RTC ticks in Sleep mode, the wake-up latency included
    uint32_t late;                  // Sleeps that ended after NimBLE's next timer (should stay 0)
    int32_t margin_min;             // fewest RTC ticks from a Sleep's end to NimBLE's next timer
    uint32_t oversleep;             // longer than FreeRTOS allowed (the excess counts at the next)
    uint32_t early;                 // Sleeps ended > 2 ticks before the planned wake-up (a pin)

}ch592_port_sleep_stats_t;

const ch592_port_sleep_stats_t *ch592_port_get_sleep_stats(void);

// portSUPPRESS_TICKS_AND_SLEEP at levels 2 and 3: for FreeRTOS's idle task, scheduler suspended
void ch592_port_sleep(TickType_t idle_ticks);

/*
 * true: no sleep at levels 2 and 3 (the idle task spins at full current) until false or a reset. A
 * debug probe cannot attach while the chip is in Sleep mode.
 */
void ch592_port_sleep_hold(bool on);

// Held for this many ms after boot (0: off), so that a probe can reach a board that keeps resetting
#ifndef CH592_PORT_SLEEP_BOOT_HOLD_MS
#define CH592_PORT_SLEEP_BOOT_HOLD_MS   0
#endif

// Once, from main() before the scheduler. The port keeps the pointer: *cfg must stay valid.
ch592_port_err_t ch592_port_init(const ch592_port_cfg_t *cfg);

// After ch592_port_init() and the application's GAP/GATT set-up
ch592_port_err_t ch592_port_start(void);

// The configuration given to ch592_port_init(); NULL before
const ch592_port_cfg_t *ch592_port_get_cfg(void);

void ch592_port_get_stats(ch592_port_stats_t *stats);

// The NimBLE task; NULL before ch592_port_start()
TaskHandle_t ch592_port_get_ble_task(void);

// Clears crit_max_x10 and tick_max_x10, to measure one phase
void ch592_port_reset_timing(void);

/*
 * The RTC did not step for CH592_PORT_LF_STOP_CYCLES (33 of its periods): the 32 kHz clock has
 * stopped. NimBLE, the sleep and the radio's timing have no other source, so this resets the chip;
 * at boot wch_rtc_init_lse_or_lsi() falls back to the LSI if the crystal does not start.
 */
#define CH592_PORT_LF_STOP_CYCLES   (CH592_PORT_SYSCLK_HZ / 1000u)
void ch592_port_lf_stopped(void) __attribute__((noreturn));

/*
 * Fatal error: every interrupt off, the radio stopped, then a reset through the watchdog
 * (system_reset(), ~0.56 s). NimBLE's asserts and the application's fatal errors end here. The
 * arguments are ignored.
 */
void ch592_port_panic(const char *name, const uint32_t *words, int nwords, uint32_t led_mask) __attribute__((noreturn));
