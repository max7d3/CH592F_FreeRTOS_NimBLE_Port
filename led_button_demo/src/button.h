#pragma once

/*
 * button: the button on BUTTON_MASK (board.h, port B), debounced. Not thread-safe: call it from one
 * task (here the NimBLE task, app_ble.c).
 *
 * An edge on the pin raises port B's interrupt, which also wakes the chip from Sleep, and calls
 * on_edge. The caller then runs button_poll() every BUTTON_POLL_MS until button_settled() returns
 * true. Between presses nothing polls, so the button does not wake the chip.
 *
 * A new level counts after BUTTON_STABLE_READS equal reads in a row, 20-40 ms after the pin has
 * settled. A level shorter than BUTTON_POLL_MS can be missed.
 */

#include <stdbool.h>
#include <stdint.h>

#define BUTTON_POLL_MS          20
#define BUTTON_STABLE_READS     2

#define BUTTON_LEVEL_LOW        0       // pressed (the button pulls the pin to GND)
#define BUTTON_LEVEL_HIGH       1       // released (pull-up)

/*
 * Sets the pin to input with pull-up and takes the first read as the level. Call it before the
 * scheduler starts. on_edge runs in port B's interrupt (priority 0x80, kernel aware): it may call
 * FromISR functions and ble_npl_callout_reset(). The interrupt is off until the first
 * button_settled(), and after each edge until the next one.
 */
void button_init(void (*on_edge)(void));

// One read. True if the debounced level changed: *level is the new one. Else *level is not written.
bool button_poll(uint8_t *level);

// After button_poll(). True: the level is stable and the interrupt is armed. False: poll again.
bool button_settled(void);

// Calls on_edge as an edge on the pin does, for tests
void button_kick(void);

// The debounced level: BUTTON_LEVEL_LOW or BUTTON_LEVEL_HIGH
uint8_t button_get_level(void);
