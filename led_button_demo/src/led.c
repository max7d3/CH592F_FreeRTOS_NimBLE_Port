// led.c: the LED task and its command queue (led.h)

#include "led.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "system_ch592.h"
#include "board.h"

// Static memory: there is no heap (configSUPPORT_DYNAMIC_ALLOCATION 0)
static StaticTask_t led_tcb;
static StackType_t led_stack[LED_STACK_WORDS];
static TaskHandle_t led_task_handle;

static StaticQueue_t led_queue_cb;
static uint8_t led_queue_buf[LED_QUEUE_LEN * sizeof(led_cmd_t)];
static QueueHandle_t led_queue;

// ---- the pin ----

static void led_pin_init(void)
{
    R32_PA_PD_DRV |= LED_MASK;          // 20 mA drive
    R32_PA_DIR |= LED_MASK;             // output
}

static void led_pin_set(bool on)
{
    // read-modify-write of the whole port: other tasks may change other bits
    taskENTER_CRITICAL();

    if (on == LED_ON_LEVEL_HIGH)
    {
        R32_PA_OUT |= LED_MASK;
    }
    else
    {
        R32_PA_OUT &= ~LED_MASK;
    }

    taskEXIT_CRITICAL();
}

// Half the blink period in ticks
static TickType_t led_half_period(uint8_t rate_hz)
{
    TickType_t t = pdMS_TO_TICKS(500u / rate_hz);

    return t > 0 ? t : 1;
}

// ---- the task ----

static void led_task(void *arg)
{
    uint8_t rate_hz = LED_RATE_DEFAULT_HZ;
    bool blinking = true;
    bool on = true;
    TickType_t next = xTaskGetTickCount() + led_half_period(rate_hz);   // the next toggle
    led_cmd_t cmd;

    (void)arg;

    led_pin_set(on);

    for (;;)
    {
        TickType_t wait = portMAX_DELAY;       // steady on: wait for a command only

        if (blinking == true)
        {
            TickType_t now = xTaskGetTickCount();

            // ticks until the toggle, 0 if it is due or late
            wait = (TickType_t)(next - now) <= led_half_period(rate_hz) ? (TickType_t)(next - now) : 0;
        }

        if (xQueueReceive(led_queue, &cmd, wait) == pdTRUE)
        {
            switch (cmd.type)
            {
                case LED_CMD_SET_RATE:
                    rate_hz = cmd.value;
                    break;

                case LED_CMD_SET_BLINK:
                    blinking = cmd.value != 0;

                    if (blinking == false)
                    {
                        on = true;
                        led_pin_set(on);
                    }
                    break;

                default:
                    break;
            }

            // restart the half period, with the new rate
            next = xTaskGetTickCount() + led_half_period(rate_hz);
            continue;
        }

        // the queue wait timed out: the toggle is due
        on = !on;
        led_pin_set(on);
        next += led_half_period(rate_hz);
    }
}

// ---- public ----

void led_start(void)
{
    led_pin_init();

    led_queue = xQueueCreateStatic(LED_QUEUE_LEN, sizeof(led_cmd_t), led_queue_buf, &led_queue_cb);
    led_task_handle = xTaskCreateStatic(led_task, "led", LED_STACK_WORDS, NULL, LED_TASK_PRIO, led_stack, &led_tcb);
}

bool led_send(const led_cmd_t *cmd)
{
    switch (cmd->type)
    {
        case LED_CMD_SET_RATE:
            if (cmd->value < LED_RATE_MIN_HZ || cmd->value > LED_RATE_MAX_HZ)
            {
                return false;
            }
            break;

        case LED_CMD_SET_BLINK:
            if (cmd->value > 1)
            {
                return false;
            }
            break;

        default:
            return false;
    }

    // no wait for room: the caller may be the NimBLE task, which must not block
    return xQueueSend(led_queue, cmd, 0) == pdTRUE;
}

uint16_t led_get_stack_free(void)
{
    return led_task_handle != NULL ? (uint16_t)uxTaskGetStackHighWaterMark(led_task_handle) : 0;
}
