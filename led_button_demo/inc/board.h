#pragma once

/*
 * board.h: the pins of the WeAct CH592F board. Change them for another board.
 *
 * LED_MASK is a bit of port A (led.c), BUTTON_MASK a bit of port B (button.c); for the other port,
 * change the register names there. main() makes every other pin an input with pull-up. The 32.768
 * kHz crystal on X32KI / X32KO is optional (main.c, step 3).
 */

#define LED_MASK                (1u << 8)       // PA8, push-pull, 20 mA drive

// true: the LED lights when the pin is high. false: when it is low (LED to VCC).
#define LED_ON_LEVEL_HIGH       false

/*
 * PB22, the BOOT button: input with pull-up, low while pressed. PB22 is also the chip's boot pin:
 * low at power-up starts WCH's bootloader instead of the application.
 */
#define BUTTON_MASK             (1u << 22)
