/* hal_timer_ch592.h: statistics of the RTC timer (hal_timer.c), and its queue for the sleep. */
#ifndef HAL_TIMER_CH592_H
#define HAL_TIMER_CH592_H

#include <stdint.h>

struct hal_timer_ch592_stats {
    uint32_t isr_count;     /* RTC interrupts */
    uint32_t cb_count;      /* timer callbacks run */
    uint32_t cb_late_max;   /* worst callback lateness, RTC ticks */
};

extern struct hal_timer_ch592_stats g_hal_timer_ch592_stats;

/* The earliest expiry queued in *expiry, returns 1; 0 if the queue is empty. Interrupts off. */
int hal_timer_ch592_next(uint32_t *expiry);

#endif /* HAL_TIMER_CH592_H */
