// button.c: edge interrupt and debounce poll of the BOOT button (button.h)

#include "button.h"

#include "FreeRTOS.h"
#include "task.h"

#include "system_ch592.h"
#include "board.h"
#include "wch_pwr.h"

/*
 * Port B's interrupt registers have 16 bits: PB22 and PB23 use bits 8 and 9 (as in WCH's
 * GPIOB_ITModeCfg) and share them with PB8 and PB9. PB0-PB15 use the bit of their own number.
 */
#define BUTTON_INT_BIT          ((uint16_t)(BUTTON_MASK >> 14))

_Static_assert(BUTTON_MASK == (1u << 22) || BUTTON_MASK == (1u << 23), "BUTTON_INT_BIT: PB22 / PB23 only");

static uint8_t button_level;            // the debounced level
static uint8_t button_last;             // the previous read
static uint8_t button_same;             // reads in a row equal to button_last
static void (*button_on_edge)(void);

static uint8_t button_read_pin(void)
{
    return (R32_PB_PIN & BUTTON_MASK) != 0 ? BUTTON_LEVEL_HIGH : BUTTON_LEVEL_LOW;
}

// One edge; the interrupt then stays off until button_settled()
void GPIOB_IRQHandler(void)
{
    R16_PB_INT_EN &= (uint16_t)~BUTTON_INT_BIT;
    R16_PB_INT_IF = BUTTON_INT_BIT;

    if (button_on_edge != NULL)
    {
        button_on_edge();
    }
}

/*
 * Arms the edge away from level, as WCH's GPIOB_ITModeCfg(). The pin's output bit selects the edge:
 * 0 falling, 1 rising. R32_PB_CLR is write-1-to-clear. The critical section protects the
 * read-modify-writes from port B's interrupt and from other tasks.
 */
static void button_arm(uint8_t level)
{
    taskENTER_CRITICAL();

    R16_PB_INT_MODE |= BUTTON_INT_BIT;          // edge, not level

    if (level == BUTTON_LEVEL_HIGH)
    {
        R32_PB_CLR = BUTTON_MASK;               // falling: a press
    }
    else
    {
        R32_PB_OUT |= BUTTON_MASK;              // rising: a release
    }

    R16_PB_INT_IF = BUTTON_INT_BIT;
    R16_PB_INT_EN |= BUTTON_INT_BIT;

    taskEXIT_CRITICAL();
}

void button_init(void (*on_edge)(void))
{
    button_on_edge = on_edge;

    // input with pull-up, as WCH's GPIOB_ModeCfg(pin, GPIO_ModeIN_PU)
    R32_PB_PD_DRV &= ~BUTTON_MASK;      // no pull-down
    R32_PB_PU |= BUTTON_MASK;           // pull-up
    R32_PB_DIR &= ~BUTTON_MASK;         // input

    // if the pull-up has not charged the pin yet, the first polls correct this value
    button_level = button_read_pin();
    button_last = button_level;
    button_same = BUTTON_STABLE_READS;

    /*
     * The interrupt, armed later by button_settled(), also wakes the chip from Sleep. Priority 0x80
     * is kernel aware, as on_edge calls FreeRTOS through NimBLE's callout. Handlers below 0x80 are
     * zero latency and must not call FreeRTOS.
     */
    PFIC->IPRIOR[GPIO_B_IRQn] = 0x80;
    PFIC->IENR[GPIO_B_IRQn >> 5] = 1u << (GPIO_B_IRQn & 0x1F);
    wch_pwr_wake_enable(RB_SLP_GPIO_WAKE);
}

bool button_poll(uint8_t *level)
{
    uint8_t now = button_read_pin();

    if (now != button_last)
    {
        // a change or a bounce: count again
        button_last = now;
        button_same = 1;
    }
    else if (button_same < BUTTON_STABLE_READS)
    {
        button_same++;
    }

    if (button_same >= BUTTON_STABLE_READS && button_last != button_level)
    {
        button_level = button_last;
        *level = button_level;
        return true;
    }

    return false;
}

bool button_settled(void)
{
    if (button_same < BUTTON_STABLE_READS || button_last != button_level)
    {
        return false;
    }

    button_arm(button_level);

    // an edge between the last read and the arming is not latched, so read again
    return button_read_pin() == button_level;
}

void button_kick(void)
{
    if (button_on_edge != NULL)
    {
        button_on_edge();
    }
}

uint8_t button_get_level(void)
{
    return button_level;
}
