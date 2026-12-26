#pragma once

/*
 * watchdog: resets the chip after ~0.56 s with every interrupt off. Off unless APP_WATCHDOG is 1.
 *
 * The watchdog counts at Fsys / 131072 and resets the chip 256 counts after the last feed (0.56 s
 * at 60 MHz). TMR0 feeds it WATCHDOG_FEED_HZ times a second from a zero-latency interrupt, which
 * FreeRTOS critical sections do not mask. So it catches a hang with every interrupt off, but not a
 * task or a kernel-aware handler in an endless loop. Sections with every interrupt off must stay
 * below ~0.46 s; the longest of the port, a DataFlash erase, takes 30 ms at most.
 *
 * APP_WATCHDOG 1 takes TMR0 from the application. The fatal paths (fatal.h) reset without it.
 */

#ifndef APP_WATCHDOG
#define APP_WATCHDOG            0
#endif

#define WATCHDOG_FEED_HZ        10

/*
 * Starts TMR0 and the watchdog. Call it from main() just before the scheduler: interrupts must be
 * on within 0.56 s for the first feed.
 */
void watchdog_start(void);
