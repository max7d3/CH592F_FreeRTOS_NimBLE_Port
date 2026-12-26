/*
 * npl_freertos.c: NimBLE's porting layer on FreeRTOS (see include/nimble/nimble_npl_os.h).
 *
 * Event queues: an intrusive list, changed only with every interrupt off, so interrupts may post.
 * A task that finds its queue empty registers as the queue's waiter and blocks on its task
 * notification NPL_NOTIFY_INDEX; ble_npl_eventq_put() takes the waiter off and notifies it. A put
 * between "waiter set" and "block" is not lost: the notification is counted, and the take returns
 * at once.
 *
 * All waits share NPL_NOTIFY_INDEX, so a stray notification is possible. Every wait is a loop that
 * checks its condition again after each wake-up.
 *
 * Time: NPL ticks are os_cputime ticks (32768 Hz). FreeRTOS blocks in its own ticks
 * (configTICK_RATE_HZ); timeouts are rounded up to whole ones.
 *
 * Before the scheduler starts (nimble_port_init() runs from main()) nothing can block: the mutex
 * is a no-op, a semaphore pend only tries, and an event queue get returns what is there.
 */

#include <stddef.h>

#include "os/os.h"
#include "os/os_cputime.h"
#include "nimble/nimble_npl.h"
#include "system_ch592.h"

#define NPL_CPUTIME_HZ          MYNEWT_VAL(OS_CPUTIME_FREQ)

void ble_npl_hw_set_isr(int irqn, void (*addr)(void))
{
    // the vectors are static (startup_CH592.S)
    (void)irqn;
    (void)addr;
}

// NPL ticks -> FreeRTOS ticks, rounded up; FOREVER -> portMAX_DELAY
static TickType_t npl_to_rtos_ticks(ble_npl_time_t ticks)
{
    uint64_t t;

    if (ticks == BLE_NPL_TIME_FOREVER)
    {
        return portMAX_DELAY;
    }

    t = ((uint64_t)ticks * configTICK_RATE_HZ + NPL_CPUTIME_HZ - 1u) / NPL_CPUTIME_HZ;

    if (t >= portMAX_DELAY)
    {
        return portMAX_DELAY - 1u;
    }

    return (TickType_t)t;
}

static void npl_wake(TaskHandle_t task)
{
    if (npl_in_isr() == true)
    {
        BaseType_t woken = pdFALSE;

        vTaskNotifyGiveIndexedFromISR(task, NPL_NOTIFY_INDEX, &woken);
        portYIELD_FROM_ISR(woken);
    }
    else
    {
        (void)xTaskNotifyGiveIndexed(task, NPL_NOTIFY_INDEX);
    }
}

// ---- event queues ----

// In RAM (device/linker/nimble_hot.ld), because the radio interrupts post events
void ble_npl_eventq_put(struct ble_npl_eventq *evq, struct ble_npl_event *ev)
{
    TaskHandle_t waiter;
    uint32_t sr = ble_npl_hw_enter_critical();

    if (!ev->queued)
    {
        ev->next = NULL;

        if (evq->tail != NULL)
        {
            evq->tail->next = ev;
        }
        else
        {
            evq->head = ev;
        }

        evq->tail = ev;
        ev->queued = true;
    }

    waiter = evq->waiter;
    evq->waiter = NULL;
    ble_npl_hw_exit_critical(sr);

    if (waiter != NULL)
    {
        npl_wake(waiter);
    }
}

void ble_npl_eventq_remove(struct ble_npl_eventq *evq, struct ble_npl_event *ev)
{
    uint32_t sr = ble_npl_hw_enter_critical();

    if (ev->queued)
    {
        struct ble_npl_event *prev = NULL;
        struct ble_npl_event *cur = evq->head;

        while (cur != NULL && cur != ev)
        {
            prev = cur;
            cur = cur->next;
        }

        if (cur != NULL)
        {
            if (prev != NULL)
            {
                prev->next = cur->next;
            }
            else
            {
                evq->head = cur->next;
            }

            if (evq->tail == cur)
            {
                evq->tail = prev;
            }
        }

        ev->next = NULL;
        ev->queued = false;
    }

    ble_npl_hw_exit_critical(sr);
}

// Pops the first event. If there is none and `wait` is set, registers the current task as the waiter.
static struct ble_npl_event *npl_pop(struct ble_npl_eventq *evq, bool wait)
{
    uint32_t sr = ble_npl_hw_enter_critical();
    struct ble_npl_event *ev = evq->head;

    if (ev != NULL)
    {
        evq->head = ev->next;

        if (evq->head == NULL)
        {
            evq->tail = NULL;
        }

        ev->next = NULL;
        ev->queued = false;
    }
    else if (wait == true)
    {
        // one consumer per queue
        assert(evq->waiter == NULL || evq->waiter == xTaskGetCurrentTaskHandle());
        evq->waiter = xTaskGetCurrentTaskHandle();
    }

    ble_npl_hw_exit_critical(sr);

    return ev;
}

struct ble_npl_event *ble_npl_eventq_get(struct ble_npl_eventq *evq, ble_npl_time_t tmo)
{
    TickType_t wait;
    TickType_t start;
    uint32_t sr;
    bool can_block = tmo != 0 && ble_npl_os_started() == true && npl_in_isr() == false;
    struct ble_npl_event *ev = npl_pop(evq, can_block);

    if (ev != NULL || can_block == false)
    {
        return ev;
    }

    wait = npl_to_rtos_ticks(tmo);
    start = xTaskGetTickCount();

    for (;;)
    {
        TickType_t left = portMAX_DELAY;

        if (wait != portMAX_DELAY)
        {
            TickType_t gone = xTaskGetTickCount() - start;

            if (gone >= wait)
            {
                break;
            }

            left = wait - gone;
        }

        (void)ulTaskNotifyTakeIndexed(NPL_NOTIFY_INDEX, pdTRUE, left);

        ev = npl_pop(evq, true);

        if (ev != NULL)
        {
            return ev;
        }
    }

    // timed out
    sr = ble_npl_hw_enter_critical();

    if (evq->waiter == xTaskGetCurrentTaskHandle())
    {
        evq->waiter = NULL;
    }

    ble_npl_hw_exit_critical(sr);

    return npl_pop(evq, false);
}

// ---- the NimBLE task: both queues on one task ----

static TaskHandle_t s_ble_task;             // the task in ble_npl_ch592_run(), or NULL
static struct ble_npl_eventq *s_ll_evq;     // the link layer's queue

static bool npl_on_ble_task(void)
{
    return s_ble_task != NULL && xTaskGetCurrentTaskHandle() == s_ble_task;
}

void ble_npl_ch592_run(struct ble_npl_eventq *ll, struct ble_npl_eventq *host)
{
    TaskHandle_t self = xTaskGetCurrentTaskHandle();

    s_ll_evq = ll;
    s_ble_task = self;

    for (;;)
    {
        struct ble_npl_event *ev = npl_pop(ll, false);
        uint32_t sr;
        bool idle;

        if (ev == NULL)
        {
            ev = npl_pop(host, false);
        }

        if (ev != NULL)
        {
            ble_npl_event_run(ev);
            continue;
        }

        // both empty: register on both in one critical section, so that a later put notifies this task
        sr = ble_npl_hw_enter_critical();
        idle = ll->head == NULL && host->head == NULL;

        if (idle == true)
        {
            ll->waiter = self;
            host->waiter = self;
        }

        ble_npl_hw_exit_critical(sr);

        if (idle == true)
        {
            (void)ulTaskNotifyTakeIndexed(NPL_NOTIFY_INDEX, pdTRUE, portMAX_DELAY);
        }
    }
}

/*
 * Blocks until notified or for `ticks`. On the NimBLE task it runs one pending LL event instead
 * and returns, or blocks registered as the LL queue's waiter too, so that an LL event ends the wait.
 */
static void npl_block(TickType_t ticks)
{
    if (npl_on_ble_task() == true)
    {
        struct ble_npl_event *ev = npl_pop(s_ll_evq, true);

        if (ev != NULL)
        {
            ble_npl_event_run(ev);
            return;
        }
    }

    (void)ulTaskNotifyTakeIndexed(NPL_NOTIFY_INDEX, pdTRUE, ticks);
}

void ble_npl_ch592_wait(TickType_t ticks)
{
    if (ble_npl_os_started() == false || npl_in_isr() == true)
    {
        return;
    }

    npl_block(ticks);
}

// Ticks left of a wait that began at `start`, 0 if it is over
static TickType_t npl_left(TickType_t wait, TickType_t start)
{
    TickType_t gone;

    if (wait == portMAX_DELAY)
    {
        return portMAX_DELAY;
    }

    gone = xTaskGetTickCount() - start;

    return gone >= wait ? 0 : wait - gone;
}

// ---- mutex: recursive, because the host nests its lock ----

ble_npl_error_t ble_npl_mutex_init(struct ble_npl_mutex *mu)
{
    if (mu == NULL)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    memset(mu, 0, sizeof(*mu));
    mu->inited = 1;

    return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_mutex_pend(struct ble_npl_mutex *mu, ble_npl_time_t timeout)
{
    TaskHandle_t self;
    TickType_t wait;
    TickType_t start;

    if (mu == NULL || mu->inited == 0)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    if (ble_npl_os_started() == false)
    {
        return BLE_NPL_OK;          // only main() runs: nothing to lock against
    }

    assert(npl_in_isr() == false);

    self = xTaskGetCurrentTaskHandle();
    wait = npl_to_rtos_ticks(timeout);
    start = xTaskGetTickCount();

    for (;;)
    {
        TickType_t left;
        bool slot = false;
        uint32_t sr = ble_npl_hw_enter_critical();

        if (mu->owner == NULL || mu->owner == self)
        {
            mu->owner = self;
            mu->count++;

            for (int i = 0; i < NPL_MUTEX_WAITERS; i++)
            {
                if (mu->waiter[i] == self)
                {
                    mu->waiter[i] = NULL;
                }
            }

            ble_npl_hw_exit_critical(sr);
            return BLE_NPL_OK;
        }

        for (int i = 0; i < NPL_MUTEX_WAITERS && slot == false; i++)
        {
            slot = mu->waiter[i] == self;
        }

        for (int i = 0; i < NPL_MUTEX_WAITERS && slot == false; i++)
        {
            if (mu->waiter[i] == NULL)
            {
                mu->waiter[i] = self;
                slot = true;
            }
        }

        ble_npl_hw_exit_critical(sr);

        left = timeout == 0 ? 0 : npl_left(wait, start);

        if (left == 0)
        {
            break;
        }

        npl_block(slot == true ? left : 1);
    }

    // timed out
    {
        uint32_t sr = ble_npl_hw_enter_critical();

        for (int i = 0; i < NPL_MUTEX_WAITERS; i++)
        {
            if (mu->waiter[i] == self)
            {
                mu->waiter[i] = NULL;
            }
        }

        ble_npl_hw_exit_critical(sr);
    }

    return BLE_NPL_TIMEOUT;
}

ble_npl_error_t ble_npl_mutex_release(struct ble_npl_mutex *mu)
{
    TaskHandle_t wake[NPL_MUTEX_WAITERS];
    uint32_t sr;

    if (mu == NULL || mu->inited == 0)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    if (ble_npl_os_started() == false)
    {
        return BLE_NPL_OK;
    }

    assert(npl_in_isr() == false);

    sr = ble_npl_hw_enter_critical();

    if (mu->owner != xTaskGetCurrentTaskHandle() || mu->count == 0)
    {
        ble_npl_hw_exit_critical(sr);
        return BLE_NPL_BAD_MUTEX;
    }

    for (int i = 0; i < NPL_MUTEX_WAITERS; i++)
    {
        wake[i] = NULL;
    }

    if (--mu->count == 0)
    {
        mu->owner = NULL;

        // wake every waiter: one gets the mutex, the others wait again
        for (int i = 0; i < NPL_MUTEX_WAITERS; i++)
        {
            wake[i] = mu->waiter[i];
            mu->waiter[i] = NULL;
        }
    }

    ble_npl_hw_exit_critical(sr);

    for (int i = 0; i < NPL_MUTEX_WAITERS; i++)
    {
        if (wake[i] != NULL)
        {
            npl_wake(wake[i]);
        }
    }

    return BLE_NPL_OK;
}

// ---- semaphore: counting, one waiter slot ----

ble_npl_error_t ble_npl_sem_init(struct ble_npl_sem *sem, uint16_t tokens)
{
    if (sem == NULL)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    sem->count = tokens;
    sem->waiter = NULL;
    sem->inited = 1;

    return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_sem_pend(struct ble_npl_sem *sem, ble_npl_time_t timeout)
{
    TaskHandle_t self = NULL;
    TickType_t wait;
    TickType_t start;
    bool can_block;

    if (sem == NULL || sem->inited == 0)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    can_block = timeout != 0 && ble_npl_os_started() == true && npl_in_isr() == false;

    if (can_block == true)
    {
        self = xTaskGetCurrentTaskHandle();
    }

    wait = npl_to_rtos_ticks(timeout);
    start = can_block == true ? xTaskGetTickCount() : 0;

    for (;;)
    {
        TickType_t left;
        bool slot = false;
        uint32_t sr = ble_npl_hw_enter_critical();

        if (sem->count > 0)
        {
            sem->count--;

            if (self != NULL && sem->waiter == self)
            {
                sem->waiter = NULL;
            }

            ble_npl_hw_exit_critical(sr);
            return BLE_NPL_OK;
        }

        if (can_block == true && (sem->waiter == NULL || sem->waiter == self))
        {
            sem->waiter = self;
            slot = true;
        }

        ble_npl_hw_exit_critical(sr);

        left = can_block == true ? npl_left(wait, start) : 0;

        if (left == 0)
        {
            break;
        }

        npl_block(slot == true ? left : 1);
    }

    if (self != NULL)
    {
        uint32_t sr = ble_npl_hw_enter_critical();

        if (sem->waiter == self)
        {
            sem->waiter = NULL;
        }

        ble_npl_hw_exit_critical(sr);
    }

    return BLE_NPL_TIMEOUT;
}

ble_npl_error_t ble_npl_sem_release(struct ble_npl_sem *sem)
{
    TaskHandle_t waiter;
    uint32_t sr;

    if (sem == NULL || sem->inited == 0)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    sr = ble_npl_hw_enter_critical();

    if (sem->count == UINT16_MAX)
    {
        ble_npl_hw_exit_critical(sr);
        return BLE_NPL_ERROR;
    }

    sem->count++;
    waiter = sem->waiter;
    sem->waiter = NULL;
    ble_npl_hw_exit_critical(sr);

    if (waiter != NULL && ble_npl_os_started() == true)
    {
        npl_wake(waiter);
    }

    return BLE_NPL_OK;
}

// ---- callouts: os_cputime timers (the RTC compare) that post an event ----

// Runs in the RTC interrupt
static void npl_callout_timer_cb(void *arg)
{
    struct ble_npl_callout *co = arg;

    co->active = false;

    if (co->evq != NULL)
    {
        ble_npl_eventq_put(co->evq, &co->ev);
    }
    else
    {
        co->ev.fn(&co->ev);
    }
}

void ble_npl_callout_init(struct ble_npl_callout *co, struct ble_npl_eventq *evq, ble_npl_event_fn *ev_cb, void *ev_arg)
{
    memset(co, 0, sizeof(*co));
    co->evq = evq;
    ble_npl_event_init(&co->ev, ev_cb, ev_arg);
    os_cputime_timer_init(&co->tmr, npl_callout_timer_cb, co);
}

ble_npl_error_t ble_npl_callout_reset(struct ble_npl_callout *co, ble_npl_time_t ticks)
{
    uint32_t sr;

    if (ticks > (ble_npl_time_t)INT32_MAX)
    {
        return BLE_NPL_INVALID_PARAM;
    }

    sr = ble_npl_hw_enter_critical();
    ble_npl_callout_stop(co);       // also removes an expiry event that is already queued
    co->active = true;
    os_cputime_timer_start(&co->tmr, os_cputime_get32() + ticks);
    ble_npl_hw_exit_critical(sr);

    return BLE_NPL_OK;
}

void ble_npl_callout_stop(struct ble_npl_callout *co)
{
    uint32_t sr = ble_npl_hw_enter_critical();

    os_cputime_timer_stop(&co->tmr);
    co->active = false;

    if (co->evq != NULL)
    {
        ble_npl_eventq_remove(co->evq, &co->ev);
    }

    ble_npl_hw_exit_critical(sr);
}

// ---- time ----

ble_npl_error_t ble_npl_time_ms_to_ticks(uint32_t ms, ble_npl_time_t *out_ticks)
{
    uint64_t t = ((uint64_t)ms * NPL_CPUTIME_HZ + 999u) / 1000u;

    // the longest time a callout takes: 18.2 h
    if (t > INT32_MAX)
    {
        return BLE_NPL_EINVAL;
    }

    *out_ticks = (ble_npl_time_t)t;
    return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_time_ticks_to_ms(ble_npl_time_t ticks, uint32_t *out_ms)
{
    *out_ms = (uint32_t)(((uint64_t)ticks * 1000u) / NPL_CPUTIME_HZ);
    return BLE_NPL_OK;
}

uint32_t ble_npl_time_ticks_to_ms32(ble_npl_time_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * 1000u) / NPL_CPUTIME_HZ);
}

void ble_npl_time_delay(ble_npl_time_t ticks)
{
    if (ble_npl_os_started() == true && npl_in_isr() == false)
    {
        TickType_t wait = npl_to_rtos_ticks(ticks);
        TickType_t start = xTaskGetTickCount();
        TickType_t left;

        if (npl_on_ble_task() == false)
        {
            vTaskDelay(wait);
            return;
        }

        // on the NimBLE task the LL's events run meanwhile
        while ((left = npl_left(wait, start)) != 0)
        {
            npl_block(left);
        }

        return;
    }

    {
        ble_npl_time_t start = ble_npl_time_get();

        while ((ble_npl_time_t)(ble_npl_time_get() - start) < ticks)
        {
        }
    }
}
