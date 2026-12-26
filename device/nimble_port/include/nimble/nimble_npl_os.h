#pragma once

/*
 * nimble_npl_os.h: NimBLE's porting layer (NPL) on FreeRTOS, for the CH592.
 *
 * NimBLE's own porting/npl/freertos does not fit: its interrupt check reads the Cortex-M
 * SCB->ICSR, it creates semaphores and timers on the heap, and its ble_npl_time_ticks_to_ms()
 * calls itself.
 *
 *   - Time is os_cputime: the RTC at 32768 Hz. Callouts are hal_timer entries (the RTC compare)
 *     that post their event from the RTC interrupt. No FreeRTOS software timers.
 *   - An event queue is an intrusive list, safe from interrupts, plus the one task that waits on
 *     it. A put wakes that task with a task notification (index NPL_NOTIFY_INDEX; index 0 is the
 *     application's).
 *   - One task runs both of NimBLE's queues (ble_npl_ch592_run): the link layer's events first,
 *     one host event at a time between them. While that task waits for a mutex, a semaphore or a
 *     delay it keeps running the LL's events, because the host waits for the LL's answer to each
 *     HCI command and the same task must produce it. This is safe because LL events never call
 *     the host: they post to its queue or release the HCI semaphore.
 *   - The mutex and the semaphore are a count, an owner and the waiting tasks, woken by
 *     notification. No priority inheritance: while an application task holds the host's lock, the
 *     NimBLE task waits for it, but still runs the LL.
 *   - Critical sections switch every interrupt off, the radio's included, because NimBLE's
 *     sections protect state shared with the radio interrupts. They are not FreeRTOS's.
 *   - Only kernel-aware interrupts (priority 0x80..0xE0) may call the NPL: the LLE and the RTC
 *     interrupt are 0x80. The BB interrupt (0x00) must not. In an interrupt an event get or a
 *     semaphore pend only tries, and the mutex asserts.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "syscfg/syscfg.h"
#include "hal/hal_timer.h"
#include "nimble/nimble_npl_atomic_builtin.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_NPL_OS_ALIGNMENT    4

// NPL time unit: one os_cputime tick, 1/32768 s
#define BLE_NPL_TIME_FOREVER    (0xFFFFFFFFu)

/*
 * The task-notification index of every NPL wait. FreeRTOSConfig.h:
 * configTASK_NOTIFICATION_ARRAY_ENTRIES must be greater.
 */
#define NPL_NOTIFY_INDEX        1

#if (configTASK_NOTIFICATION_ARRAY_ENTRIES <= NPL_NOTIFY_INDEX)
#error "nimble_npl_os.h: configTASK_NOTIFICATION_ARRAY_ENTRIES must be > NPL_NOTIFY_INDEX"
#endif

#if (configSUPPORT_STATIC_ALLOCATION != 1) || (INCLUDE_xTaskGetCurrentTaskHandle != 1)
#error "nimble_npl_os.h: needs static allocation and xTaskGetCurrentTaskHandle"
#endif

/*
 * Tasks that can wait on one mutex by notification: the NimBLE task and the application's tasks
 * that call NimBLE. A waiter that finds no slot polls every FreeRTOS tick.
 */
#ifndef NPL_MUTEX_WAITERS
#define NPL_MUTEX_WAITERS       2
#endif

typedef uint32_t ble_npl_time_t;
typedef int32_t ble_npl_stime_t;

struct ble_npl_event
{
    struct ble_npl_event *next;
    volatile bool queued;
    ble_npl_event_fn *fn;
    void *arg;
};

struct ble_npl_eventq
{
    struct ble_npl_event *head;
    struct ble_npl_event *tail;
    TaskHandle_t waiter;            // the task blocked on the queue, or NULL
};

struct ble_npl_callout
{
    struct hal_timer tmr;
    struct ble_npl_eventq *evq;
    struct ble_npl_event ev;
    volatile bool active;
};

// Recursive: count is the owner's nesting depth
struct ble_npl_mutex
{
    TaskHandle_t owner;
    uint16_t count;
    uint8_t inited;
    TaskHandle_t waiter[NPL_MUTEX_WAITERS];
};

// One waiter slot: the HCI mutex lets one task at a time wait for the HCI semaphore. A second one polls.
struct ble_npl_sem
{
    volatile uint16_t count;
    uint8_t inited;
    TaskHandle_t waiter;
};

/*
 * The small functions are static inline: nimble_npl.h includes this file before its prototypes,
 * so NimBLE's critical sections and event calls are inlined.
 */
#define BLE_NPL_INLINE  static inline __attribute__((always_inline))

// ---- critical sections ----

/*
 * Every interrupt off: gintenr (csr 0x800) bits 3 (MIE) and 7 (MPIE). Both bits, as in WCH's code,
 * because clearing MIE alone can lose MPIE when interrupt nesting is on.
 */

BLE_NPL_INLINE uint32_t ble_npl_hw_enter_critical(void)
{
    uint32_t old;

    __asm__ volatile("csrrc %0, 0x800, %1" : "=r"(old) : "r"(0x88u) : "memory");

    return old & 0x88u;
}

BLE_NPL_INLINE void ble_npl_hw_exit_critical(uint32_t ctx)
{
    __asm__ volatile("csrs 0x800, %0" : : "r"(ctx & 0x88u) : "memory");
}

BLE_NPL_INLINE bool ble_npl_hw_is_in_critical(void)
{
    uint32_t v;

    __asm__ volatile("csrr %0, 0x800" : "=r"(v));
    return (v & 0x08u) == 0;
}

// True in an interrupt handler (PFIC_GISR bit 8, GACTSTA)
BLE_NPL_INLINE bool npl_in_isr(void)
{
    return (PFIC->GISR & (1u << 8)) != 0;
}

// ---- generic ----
BLE_NPL_INLINE bool ble_npl_os_started(void)
{
    return xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
}

BLE_NPL_INLINE void *ble_npl_get_current_task_id(void)
{
    return (void *)xTaskGetCurrentTaskHandle();
}

// ---- events ----
BLE_NPL_INLINE void ble_npl_event_init(struct ble_npl_event *ev, ble_npl_event_fn *fn, void *arg)
{
    ev->next = NULL;
    ev->queued = false;
    ev->fn = fn;
    ev->arg = arg;
}

BLE_NPL_INLINE bool ble_npl_event_is_queued(struct ble_npl_event *ev)
{
    return ev->queued;
}

BLE_NPL_INLINE void *ble_npl_event_get_arg(struct ble_npl_event *ev)
{
    return ev->arg;
}

BLE_NPL_INLINE void ble_npl_event_set_arg(struct ble_npl_event *ev, void *arg)
{
    ev->arg = arg;
}

BLE_NPL_INLINE void ble_npl_event_run(struct ble_npl_event *ev)
{
    ev->fn(ev);
}

BLE_NPL_INLINE void ble_npl_eventq_init(struct ble_npl_eventq *evq)
{
    evq->head = NULL;
    evq->tail = NULL;
    evq->waiter = NULL;
}

BLE_NPL_INLINE bool ble_npl_eventq_is_empty(struct ble_npl_eventq *evq)
{
    return evq->head == NULL;
}

// ---- semaphore (init, pend, release are in npl_freertos.c) ----
BLE_NPL_INLINE uint16_t ble_npl_sem_get_count(struct ble_npl_sem *sem)
{
    return sem->count;
}

// ---- callouts (init, reset, stop are in npl_freertos.c) ----
BLE_NPL_INLINE bool ble_npl_callout_is_active(struct ble_npl_callout *co)
{
    return co->active;
}

BLE_NPL_INLINE ble_npl_time_t ble_npl_callout_get_ticks(struct ble_npl_callout *co)
{
    return co->tmr.expiry;
}

BLE_NPL_INLINE ble_npl_time_t ble_npl_callout_remaining_ticks(struct ble_npl_callout *co, ble_npl_time_t now)
{
    ble_npl_stime_t d;

    if (!co->active)
    {
        return 0;
    }

    d = (ble_npl_stime_t)(co->tmr.expiry - now);
    return d > 0 ? (ble_npl_time_t)d : 0;
}

BLE_NPL_INLINE void ble_npl_callout_set_arg(struct ble_npl_callout *co, void *arg)
{
    co->ev.arg = arg;
}

// ---- time: os_cputime ticks (32768 Hz) ----
uint32_t os_cputime_get32(void);

BLE_NPL_INLINE ble_npl_time_t ble_npl_time_get(void)
{
    return os_cputime_get32();
}

// Rounds up, as ble_npl_time_ms_to_ticks(), but saturates at the longest callout, INT32_MAX ticks (18.2 h)
BLE_NPL_INLINE ble_npl_time_t ble_npl_time_ms_to_ticks32(uint32_t ms)
{
    uint64_t t = ((uint64_t)ms * MYNEWT_VAL(OS_CPUTIME_FREQ) + 999u) / 1000u;

    return t > INT32_MAX ? INT32_MAX : (ble_npl_time_t)t;
}

// ---- the CH592 port's NimBLE task ----

/*
 * Runs both queues forever on the calling task: `ll` (g_ble_ll_data.ll_evq) first, then one event
 * of `host` (NimBLE's default queue). From then on that task's mutex, semaphore and delay waits
 * run `ll`'s events too.
 */
void ble_npl_ch592_run(struct ble_npl_eventq *ll, struct ble_npl_eventq *host) __attribute__((noreturn));

/*
 * Waits until notified (NPL_NOTIFY_INDEX) or for `ticks` FreeRTOS ticks. On the NimBLE task a
 * pending LL event runs instead, and the call returns after it. The caller checks its condition
 * in a loop. Returns at once in an interrupt or before the scheduler starts.
 */
void ble_npl_ch592_wait(TickType_t ticks);

#ifdef __cplusplus
}
#endif
