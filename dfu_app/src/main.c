/*
 * main.c: the DFU app, the second application in the flash (../../boot/image.h). Stage-0 starts it
 * when there is no valid application, or when the application asked for it. It takes a new
 * application over BLE (smp.c), writes it (image.c) and resets.
 *
 * Differences to the examples: the fast link is on, pairing and LL privacy are off (syscfg.yml);
 * its own slot (device/linker/Link.ld); WCH_DF_CODE_FLASH (project.toml), without which the code
 * flash cannot be written.
 */

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "syscfg/syscfg.h"

#include "system_ch592.h"
#include "wch_rtc.h"
#include "wch_df.h"
#include "ch592_port.h"

#include "fatal.h"
#include "sensor.h"
#include "smp.h"

#define APP_LSE_DRIVE           WCH_RTC_DRIVE_200   // the crystal's drive current, as in WCH's HAL_TimeInit

#define APP_LF_PPM              50                  // the crystal's accuracy (WCH: ClockAccuracy 50)

#if (APP_LF_PPM > MYNEWT_VAL(BLE_LL_SCA))
#error "BLE_LL_SCA (syscfg.yml) is below the crystal's accuracy"
#endif

static uint8_t app_mac[6];

// For the LSI's calibration (ch592_port.h). The ADC is used on the NimBLE task only.
static int16_t app_temperature(void *ctx)
{
    (void)ctx;

    return sensor_temperature_centi();
}

static ch592_port_cfg_t app_port_cfg =
{
    .lf_hz = 32768u,                // the crystal, or the LSI calibrated to 32768 Hz
    .lf_ppm = APP_LF_PPM,

    /*
     * NULL: the random numbers are seeded from the time, as in WCH's library, and are predictable.
     * No key depends on them here, because the DFU app does not pair.
     */
    .entropy = NULL,

    .temperature = app_temperature,

    .public_addr = NULL,            // set in main() if the chip has a MAC address
    .ctx = NULL,
};

// The factory MAC address. All 0x00 or all 0xFF: the information area is not programmed.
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

int main(void)
{
    SystemInit();

    /*
     * Every pin an input with pull-up, as in WCH's main.c with HAL_SLEEP, because floating inputs
     * draw current in Sleep (0.27 instead of 0.15 mA with open wires on the pins).
     *
     * BOARD: the DFU app runs for a whole update, or until there is a valid application. Set the
     * pins that must not be pulled up (an active-high load, a MOSFET gate) after this block.
     */
    R32_PA_PD_DRV &= ~0xFFFFFFFFu;
    R32_PA_PU |= 0xFFFFFFFFu;
    R32_PA_DIR &= ~0xFFFFFFFFu;
    R32_PB_PD_DRV &= ~0xFFFFFFFFu;
    R32_PB_PU |= 0xFFFFFFFFu;
    R32_PB_DIR &= ~0xFFFFFFFFu;

    /*
     * The 32 kHz clock. CH592_LF_LSI 0: the crystal with the load capacitance's reset value, or the
     * LSI if the crystal does not start; 1: the LSI.
     */
#if (MYNEWT_VAL(CH592_LF_LSI) == 1)
    if (wch_rtc_init() != WCH_RTC_OK)
#else
    if (wch_rtc_init_lse_or_lsi((wch_rtc_load_t)(R8_XT32K_TUNE >> 4), APP_LSE_DRIVE) != WCH_RTC_OK)
#endif
    {
        fatal_error();
    }

    if (app_read_mac(app_mac) == true)
    {
        /*
         * The application's address + 1, because phones cache a device's services by its address.
         * ../tools/dfu_upload.py --app looks for it.
         */
        app_mac[0]++;
        app_port_cfg.public_addr = app_mac;
    }

    // checks the 32 kHz clock and SysTick, then initialises NimBLE
    if (ch592_port_init(&app_port_cfg) != CH592_PORT_OK)
    {
        fatal_error();
    }

    if (smp_init() != 0)
    {
        fatal_error();
    }

    (void)ch592_port_start();       // fails only when called twice or before init

    vTaskStartScheduler();          // does not return

    fatal_error();
}
