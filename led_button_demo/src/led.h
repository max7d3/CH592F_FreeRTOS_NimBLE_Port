#pragma once

/*
 * led: the LED task. It alone drives the LED (board.h); other tasks send commands to its queue with
 * led_send(). It blinks at 1-10 Hz or keeps the LED on.
 *
 * The task blocks on its queue until the next toggle, or without a limit while the LED is steady
 * on. A command takes effect at once: it restarts the half period.
 */

#include <stdbool.h>
#include <stdint.h>

#define LED_RATE_MIN_HZ         1
#define LED_RATE_MAX_HZ         10
#define LED_RATE_DEFAULT_HZ     1

#define LED_TASK_PRIO           2       // below NimBLE (5), above idle (0)

/*
 * 512 B. The deepest path needs ~352 B: 224 B of calls and the 128-byte frame saved at a context
 * switch. Calls added to the task need more.
 */
#define LED_STACK_WORDS         128
#define LED_QUEUE_LEN           4       // commands waiting; more are refused (led_send)

typedef enum
{
    LED_CMD_SET_RATE = 0,               // value: blink rate, LED_RATE_MIN_HZ..LED_RATE_MAX_HZ
    LED_CMD_SET_BLINK = 1,              // value: 1 blink, 0 the LED steady on

}led_cmd_type_t;

typedef struct
{
    led_cmd_type_t type;
    uint8_t value;

}led_cmd_t;

// Creates the queue and the task. Call it from main(), before the scheduler starts.
void led_start(void);

/*
 * Queues a command, from any task; never blocks. False: the queue is full or the value is out of
 * range, and nothing was queued.
 */
bool led_send(const led_cmd_t *cmd);

// Words of the LED task's stack that were never used
uint16_t led_get_stack_free(void);
