#pragma once

/*
 * wch_df: the CH592's DataFlash, 32 KB of non-volatile data memory.
 *
 * Addresses are offsets, 0x0000..0x7FFF, as for WCH's EEPROM_* macros. The DataFlash is at 0x70000
 * in the CPU's map, but it is read with flash commands, not through a pointer (datasheet 4.4).
 *
 * Rules:
 *   - Every interrupt is off during a flash command, because code in flash cannot run then:
 *       erase of one page           6 / 16 / 30 ms (datasheet, min / typ / max)
 *       write, per touched page     1 /  2 /  4 ms
 *       read, per 64-byte piece     ~35 us
 *     each plus ~45 us for the overlay copy (system_ch592.h). Interrupts run between the pieces of
 *     a long read or write.
 *   - The radio misses its events meanwhile. With BLE running, call these functions only when the
 *     radio is idle, as ble_store_df does.
 *   - Buffers must be in RAM (else WCH_DF_ERR_BUF), because the flash cannot be read during a
 *     command. They need no alignment.
 *   - A write only clears bits (1 -> 0). An erase sets a 256-byte page to 0xFF.
 *   - Not reentrant, and not for interrupt handlers.
 *   - For the CH592F/X/D. The CH592A has no page erase (datasheet 4.4).
 */

#include <stdint.h>
#include <stdbool.h>

#define WCH_DF_SIZE             0x8000      // 32 KB
#define WCH_DF_PAGE_SIZE        256         // erase unit, and boundary of a page write

#define WCH_DF_ERASE_MAX_US     30000       // datasheet TFRER max
#define WCH_DF_WRITE_MAX_US     4000        // datasheet TFRPG max, per touched page

#define WCH_DF_READ_CHUNK       64          // bytes read per interrupts-off section

typedef enum
{
    WCH_DF_OK = 0,              // no error
    WCH_DF_ERR = 1,             // generic error
    WCH_DF_ERR_PARAM = 2,       // NULL buffer
    WCH_DF_ERR_RANGE = 3,       // outside the DataFlash (wch_cf_*: outside the application slot)
    WCH_DF_ERR_ALIGN = 4,       // address not on a 256-byte page (wch_cf_erase: 4 KB sector)
    WCH_DF_ERR_BUF = 5,         // buffer not in RAM
    WCH_DF_ERR_TIMEOUT = 6,     // the flash is still busy after 0x80000 status polls

}wch_df_err_t;

wch_df_err_t wch_df_read(uint32_t addr, uint32_t len, uint8_t *output);
wch_df_err_t wch_df_write(uint32_t addr, uint32_t len, const uint8_t *data);
wch_df_err_t wch_df_erase(uint32_t addr);

/*
 * Longest interrupts-off section of each kind in us, the overlay copy in and out included, and the
 * longest overlay copy alone. Measured with SysTick.
 */
typedef struct
{
    uint16_t read_us_max;               // a read piece, the MAC address, a code flash command
    uint16_t write_us_max;              // one page's part of a write
    uint16_t erase_us_max;
    uint16_t ovl_us_max;                // system_ovl_load + system_ovl_unload

}wch_df_timing_t;

const wch_df_timing_t *wch_df_get_timing(void);

// The factory MAC address (WCH's GetMACAddress), least significant byte first, as BLE wants it
wch_df_err_t wch_df_read_mac(uint8_t mac[6]);

/*
 * Leaves the flash idle, for wch_pwr_sleep(), which powers it off. Sends the command sequence of a
 * MAC address read and drops the data, as WCH's LowPower_Sleep() does with GetMACAddress().
 */
void wch_df_flash_idle(void);

/*
 * Immediate reset, as WCH's SYS_ResetExecute(): the flash's own reset, then RB_SOFTWARE_RESET.
 * keep goes to R8_GLOB_RESET_KEEP, which survives every reset but a power-on. With IMG_KEEP_DFU
 * (boot/image.h) stage-0 starts the DFU app.
 */
void wch_df_chip_reset(uint8_t keep) __attribute__((noreturn));

/*
 * Code flash commands, for the DFU app only (WCH_DF_CODE_FLASH=1 in its project.toml). They accept
 * only the application slot (boot/image.h), never stage-0 or the DFU app. Every interrupt is off
 * during a command, as for the DataFlash.
 */
#ifndef WCH_DF_CODE_FLASH
#define WCH_DF_CODE_FLASH       0
#endif

#if WCH_DF_CODE_FLASH
#define WCH_CF_SECTOR           4096u

wch_df_err_t wch_cf_erase(uint32_t addr);                               // one 4 KB sector
wch_df_err_t wch_cf_write_page(uint32_t addr, const uint32_t *page);    // 256 bytes, from RAM
#endif
