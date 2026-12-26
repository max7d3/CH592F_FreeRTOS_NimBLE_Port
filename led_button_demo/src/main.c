/*
 * main.c: BLE peripheral with an LED and a button, on NimBLE and FreeRTOS (app_ble.h, board.h).
 *
 * Tasks and priorities:
 *   "ble"  5  NimBLE's link layer and host; runs all callbacks of app_ble.c
 *   "led"  2  the LED (led.c), controlled by commands on its queue
 *   idle   0  sleeps between events (CH592_PORT_SLEEP in FreeRTOSConfig.h)
 *
 *   central --write--> app_ble.c --led_cmd_t on a queue--> led.c --> PA8
 *   central <--notify-- app_ble.c <--edge interrupt, then polled-- PB22
 *
 * Create own tasks in step 6 with a priority below 5. The order of the steps in main() matters.
 * Interrupts are off until the first task runs. A failure ends in a reset (fatal.h).
 */

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "syscfg/syscfg.h"
#include "system_ch592.h"
#include "board.h"
#include "wch_rtc.h"
#include "wch_df.h"
#include "ch592_port.h"

#include "app_ble.h"
#include "led.h"
#include "fatal.h"
#include "sensor.h"
#include "watchdog.h"

#define APP_LSE_DRIVE           WCH_RTC_DRIVE_200   // the crystal's drive current, as in WCH's HAL_TimeInit

#define APP_LF_PPM              50                  // the crystal's accuracy, from its datasheet

#if (APP_LF_PPM > MYNEWT_VAL(BLE_LL_SCA))
#error "BLE_LL_SCA (syscfg.yml) is below the crystal's accuracy"
#endif

static uint8_t app_mac[6];

/*
 * The chip's temperature for the port, which calibrates the LSI again when it changes. Called only
 * while the RTC runs on the LSI, on the NimBLE task. The ADC must not be used by another task at
 * the same time.
 */
static int16_t app_temperature(void *ctx)
{
    (void)ctx;

    return sensor_temperature_centi();
}

// The configuration of the BLE port (ch592_port.h)
static ch592_port_cfg_t app_port_cfg =
{
    .lf_hz = 32768u,                // the crystal and the calibrated LSI
    .lf_ppm = APP_LF_PPM,

    /*
     * NULL: the random numbers, and with them the pairing keys, are seeded from the time at boot
     * and are predictable, as with WCH's library. A product that relies on encryption needs a
     * source here.
     */
    .entropy = NULL,

    .temperature = app_temperature,

    .public_addr = NULL,            // set in main() if the chip has a MAC address
    .ctx = NULL,
};

// False on a read error or if no factory address is programmed (all 0x00 or all 0xFF)
static bool app_read_mac(uint8_t mac[6])
{
    uint8_t all = 0xFF;
    uint8_t any = 0;

    if (wch_df_read_mac(mac) != WCH_DF_OK)
    {
        return false;
    }

    for (int i = 0; i < 6; i++)
    {
        all &= mac[i];
        any |= mac[i];
    }

    return all != 0xFF && any != 0;
}

#if (CH592_PORT_SLEEP == 1)
/*
 * The core waits for the next interrupt, the 1 ms tick at the latest. SLEEPDEEP is cleared as in
 * WCH's LowPower_Idle().
 */
void vApplicationIdleHook(void)
{
    PFIC->SCTLR &= ~(1u << 2);
    __WFI();
}
#endif

int main(void)
{
    // 1. 60 MHz from the PLL, and SysTick running free: the delays and all steps below need both.
    SystemInit();

    /*
     * 2. The pins (BOARD: adapt). Every pin becomes an input with pull-up, because a floating input
     * draws current in Sleep. Set the pins that must not be pulled up (an enable input, a MOSFET
     * gate) right after this block, and also in dfu_app/src/main.c, which runs during an update.
     * The LED and the button get their own setting in step 6.
     */
    R32_PA_PD_DRV &= ~0xFFFFFFFFu;
    R32_PA_PU |= 0xFFFFFFFFu;
    R32_PA_DIR &= ~0xFFFFFFFFu;
    R32_PB_PD_DRV &= ~0xFFFFFFFFu;
    R32_PB_PU |= 0xFFFFFFFFu;
    R32_PB_DIR &= ~0xFFFFFFFFu;

    /*
     * 3. The 32 kHz clock, before ch592_port_init(), which checks its rate. It is the crystal, or
     * the calibrated LSI if the crystal does not start within 5 s. With CH592_LF_LSI 1 (syscfg.yml)
     * it is always the LSI: set this here and in dfu_app for a board without the crystal. The load
     * capacitance keeps its register value; the crystal on the board may need another
     * wch_rtc_load_t.
     */
#if (MYNEWT_VAL(CH592_LF_LSI) == 1)
    if (wch_rtc_init() != WCH_RTC_OK)
#else
    if (wch_rtc_init_lse_or_lsi((wch_rtc_load_t)(R8_XT32K_TUNE >> 4), APP_LSE_DRIVE) != WCH_RTC_OK)
#endif
    {
        fatal_error();
    }

    // 4. The public address. Without one, app_ble.c uses a random static address.
    if (app_read_mac(app_mac) == true)
    {
        app_port_cfg.public_addr = app_mac;
    }

    // 5. The BLE port: checks the clocks, then initialises NimBLE. No NimBLE call before this.
    if (ch592_port_init(&app_port_cfg) != CH592_PORT_OK)
    {
        fatal_error();
    }

    // 6. The application, between ch592_port_init() and ch592_port_start()
    if (app_ble_init() != 0)
    {
        fatal_error();
    }

    led_start();

    // 7. The NimBLE task, then the scheduler
    (void)ch592_port_start();       // only fails when called twice or before init

#if (APP_WATCHDOG == 1)
    watchdog_start();
#endif

    vTaskStartScheduler();          // does not return

    fatal_error();
}
