#pragma once

/*
 * ble_store_df: NimBLE's bond store in the CH592's DataFlash, in place of ble_store_config, which
 * keeps every bond in RAM. It sets the read, write and delete callbacks (ble_hs_cfg.store_*_cb).
 *
 * Layout: BLE_STORE_DF_PAGES pages of 256 bytes from BLE_STORE_DF_BASE, one bond per page (format:
 * ble_store_df.c). A changed bond goes to a free page, and only then the old page is marked
 * removed (one byte: a write can clear bits without an erase). Removed pages are erased later.
 * At most BLE_STORE_MAX_BONDS bonds (syscfg.yml); when a new one does not fit,
 * ble_hs_cfg.store_status_cb decides (one of the two functions below).
 *
 * RAM: 10 bytes of index per page, and the record of the bond being changed (165 bytes at most
 * with 4 CCCDs) until it is written. Reads go to the flash.
 *
 * The radio: a DataFlash operation keeps every interrupt off (device/hal/wch_df.h): ~80 us per
 * 64 bytes read, 1-4 ms per write, 6-30 ms per erase. So each one waits until the radio is idle
 * and the link layer's next scheduled event is far enough away ("quiet"):
 *   - Reads (keys at the start of encryption, CCCDs) wait in the caller; on the NimBLE task the
 *     link layer's events run meanwhile. After 50 ms an idle radio is enough, after 3 s nothing
 *     is waited for.
 *   - Writes run from a callout on the NimBLE task, 20 ms after the last change (one pass for a
 *     whole pairing), retried every 1 ms. Once the change is 2 s old an idle radio is enough: an
 *     erase may then cost a connection event or two, which the link survives.
 *   - Erases that no write needs always wait for quiet.
 */

#include <stdbool.h>
#include <stdint.h>

#include "syscfg/syscfg.h"

// DataFlash offset of the bond area, page aligned
#ifndef BLE_STORE_DF_BASE
#define BLE_STORE_DF_BASE       0x7000u
#endif

// One page per bond, as many again for copy-on-write. At least BLE_STORE_MAX_BONDS + 1, at most 64.
#ifndef BLE_STORE_DF_PAGES
#define BLE_STORE_DF_PAGES      (2 * MYNEWT_VAL(BLE_STORE_MAX_BONDS))
#endif

/*
 * CCCDs kept per bond: one for each characteristic a bonded peer subscribes to, GATT Service
 * Changed included. One more is refused. A record is 145 + 5 bytes per CCCD.
 */
#ifndef BLE_STORE_DF_CCCDS
#define BLE_STORE_DF_CCCDS      4
#endif

#define BLE_STORE_DF_PAGE_SIZE  256

enum
{
    BLE_STORE_DF_PAGE_FREE = 0,         // erased
    BLE_STORE_DF_PAGE_VALID = 1,        // holds a bond
    BLE_STORE_DF_PAGE_DEAD = 2,         // removed or damaged: to erase
    BLE_STORE_DF_PAGE_BAD = 3,          // an erase or write failed: unused until a reboot rescans it
};

typedef struct
{
    uint8_t pages;                      // pages in the area
    uint8_t valid;                      // pages holding a bond
    uint8_t free;                       // pages erased
    uint8_t dead;                       // pages waiting for an erase
    uint8_t bonds;                      // bonds (the one being changed included)
    uint8_t loaded;                     // bonds found at boot
    uint8_t boot_dups;                  // older records of a peer found at boot (a power loss during a change)
    uint8_t boot_bad;                   // pages found at boot damaged or in another format
    uint8_t pending;                    // a change waits to be written
    uint8_t last_err;                   // last failed operation: 1 read, 2 write, 3 erase
    uint16_t reads;                     // flash reads for NimBLE (keys, CCCDs, a record)
    uint16_t writes;                    // records written
    uint16_t marks;                     // records marked removed
    uint16_t erases;                    // pages erased
    uint16_t deferred;                  // operations put off: the radio was not quiet
    uint16_t forced;                    // operations run without quiet, after waiting too long
    uint16_t errors;                    // failed flash operations
    uint16_t full;                      // writes refused: no room for the bond or the CCCD
    uint16_t read_us_max;               // longest read, us (interrupts between its pieces included)
    uint16_t write_us_max;              // longest write, us
    uint16_t erase_us_max;              // longest erase, us
    uint16_t refused;                   // pairings refused: the store full (ble_store_df_status_refuse)
    uint32_t seq;                       // sequence number of the newest record
    uint16_t off_read_us_max;           // longest interrupts-off section of a read, us (wch_df_timing_t)
    uint16_t off_write_us_max;          // the same of a write
    uint16_t off_erase_us_max;          // the same of an erase
    uint16_t ovl_us_max;                // the overlay copy in and out, included in each of them

}ble_store_df_stats_t;

/*
 * Reads the index, keeps the newest record of each peer, erases removed pages and sets the
 * callbacks. Call from main(), after ch592_port_init() and before the scheduler.
 * Returns 0, or ble_store_df_stats_t.last_err if a flash operation failed; the store then works
 * with the pages that are left.
 */
int ble_store_df_init(void);

/*
 * For ble_hs_cfg.store_status_cb: what happens when the store is full.
 *
 * ble_store_df_status_refuse: the pairing of a new peer is refused (SM "unspecified reason",
 * before any key is made) and counted in ble_store_df_stats_t.refused. A peer that has a bond can
 * pair again, because it replaces its own. The application makes room with ble_store_clear(), or
 * ble_store_util_delete_peer() for one bond.
 *
 * ble_store_df_status_drop_oldest: the bond written longest ago is dropped, and its link
 * terminated if it has one. A reconnect writes nothing, so the peer used every day can be the
 * oldest. NimBLE's ble_store_util_status_rr() has the same policy but uses ble_gap_unpair(), which
 * keeps the bond when the controller rejects the resolving-list command (no LL privacy).
 *
 * Both refuse a CCCD when the BLE_STORE_DF_CCCDS slots of its own bond are taken, because
 * dropping another bond makes no room for it.
 *
 * Deleting a bond, in any way, also removes the peer's IRK from the controller's resolving list.
 * That preempts GAP: running advertising ends with BLE_HS_EPREEMPTED. Delete bonds on the NimBLE
 * task only (an event on its queue): from another task the locks of GAP and the host can deadlock.
 */
struct ble_store_status_event;
int ble_store_df_status_refuse(struct ble_store_status_event *event, void *arg);
int ble_store_df_status_drop_oldest(struct ble_store_status_event *event, void *arg);

// The counters, updated by this call. Reads the index without the host lock: call on the NimBLE task.
const ble_store_df_stats_t *ble_store_df_get_stats(void);
