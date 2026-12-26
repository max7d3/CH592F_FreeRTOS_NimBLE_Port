/*
 * ble_store_df.c: NimBLE's bond store in DataFlash (see include/ble_store_df.h).
 *
 * Page format 2, one bond per 256-byte page (offset, size; all little endian):
 *    0  2  magic 'B' 'D'
 *    2  1  state: 0xFF never written, 0xA5 valid, 0x00 removed
 *    3  1  format (2)
 *    4  4  sequence number
 *    8  2  payload length
 *   10  2  0xFFFF
 *   12  4  CRC-32 of the payload
 *   16     payload, at fixed offsets so that a read takes only what it needs:
 *            0  1  peer address type
 *            1  6  peer address
 *            7  1  has: bit 0 our keys, bit 1 the peer's keys
 *            8 60  our keys (zeros if absent)
 *           68 60  the peer's keys
 *          128  1  number of CCCDs
 *          129     5 per CCCD: value handle (2), flags (2), value changed (1)
 *          keys: key size, EDIV (2), Rand (8), LTK, IRK, CSRK (16 each), flags (bits 0-4: LTK,
 *          IRK, CSRK present, authenticated, SC)
 * A page in any other format is erased at boot.
 *
 * Order of a change: the bond's new record goes to a free page and is read back, and only then
 * the old page is marked removed. A power loss in between leaves two valid records of one peer:
 * at boot the higher sequence number wins. A bond that holds nothing is only marked removed.
 *
 * Locking: NimBLE calls the read, write and delete callbacks with its host lock held
 * (ble_store.c), and the callout that writes takes the same lock, so they never overlap.
 */

#include "ble_store_df.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "nimble/ble.h"
#include "os/os_cputime.h"
#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "controller/ble_ll.h"
#include "controller/ble_ll_sched.h"

#include "system_ch592.h"
#include "wch_df.h"
#include "ble_phy_ch592.h"
#include "hal_timer_ch592.h"

#define DF_PAGE                 BLE_STORE_DF_PAGE_SIZE
#define DF_PAGES                BLE_STORE_DF_PAGES
#define DF_HDR                  16
#define DF_FORMAT               2
#define DF_ST_VALID             0xA5
#define DF_ST_REMOVED           0x00

#define DF_P_TYPE               0
#define DF_P_ADDR               1
#define DF_P_HAS                7
#define DF_P_OUR                8
#define DF_P_PEER               68
#define DF_P_NCCCD              128
#define DF_P_CCCD               129
#define DF_SEC_LEN              60
#define DF_CCCD_LEN             5
#define DF_HAS_OUR              0x01u
#define DF_HAS_PEER             0x02u
#define DF_PAYLOAD_MAX          (DF_P_CCCD + DF_CCCD_LEN * BLE_STORE_DF_CCCDS)
#define DF_RECORD_MAX           (DF_HDR + DF_PAYLOAD_MAX)

#define DF_MAX_BONDS            MYNEWT_VAL(BLE_STORE_MAX_BONDS)

/*
 * The longest time of each operation, for the quiet check: wch_df.h's limits plus the overlay
 * copies. A read is at most 3 pieces of 64 bytes, ~80 us each with the overlay copies.
 */
#define DF_READ_US              300u
#define DF_WRITE_US             (WCH_DF_WRITE_MAX_US + 100u)
#define DF_ERASE_US             (WCH_DF_ERASE_MAX_US + 100u)
#define DF_GUARD_TICKS          33              // 1 ms between the end of an operation and the next radio event

#define DF_SYNC_DELAY_MS        20              // after the last change: one pass for a whole pairing
#define DF_RETRY_MS             1
#define DF_FORCE_MS             2000            // a change this old: radio idle is enough
#define DF_BG_ERASE_MS          1000            // retry period of the background erase
#define DF_READ_FORCE_MS        50              // a read in the caller: radio idle is enough after this
#define DF_WAIT_MAX_MS          3000            // a caller's wait ends here, quiet or not

_Static_assert(sizeof(ble_store_df_stats_t) == 48, "ble_store_df_stats_t: tools/bond_test.py reads it by layout");
_Static_assert(DF_RECORD_MAX <= DF_PAGE, "ble_store_df: a record must fit in a page");
_Static_assert(DF_PAGES >= DF_MAX_BONDS + 1 && DF_PAGES <= 64, "ble_store_df: pages for the bonds + one to write into");
_Static_assert(BLE_STORE_DF_BASE % DF_PAGE == 0 && BLE_STORE_DF_BASE + DF_PAGES * DF_PAGE <= WCH_DF_SIZE, "ble_store_df: the area");

typedef enum
{
    DF_OK = 0,
    DF_AGAIN = 1,               // the radio is not quiet: later
    DF_ERR = -1,

}df_rc_t;

// What the index knows of a page
typedef struct
{
    uint8_t state;              // BLE_STORE_DF_PAGE_*
    uint8_t has;                // VALID: DF_HAS_*
    uint8_t ncccd;              // VALID: CCCDs in the record
    ble_addr_t addr;            // VALID: the peer

}df_page_t;

// The bond being changed: its whole record, header and payload
typedef struct
{
    uint8_t rec[DF_RECORD_MAX];
    int8_t page;                // its record in flash (-1: none yet)
    uint8_t used;               // rec holds a bond
    uint8_t dirty;              // rec differs from the flash
    uint32_t dirty_since;       // os_cputime of the first change not written

}df_cache_t;

void ble_hs_lock(void);         // NimBLE's host lock (ble_hs_priv.h)
void ble_hs_unlock(void);
int ble_hs_pvcy_remove_entry(uint8_t addr_type, const uint8_t *addr);  // ble_hs_pvcy_priv.h

static df_page_t s_pg[DF_PAGES];
static df_cache_t s_c;
static int8_t s_mark = -1;      // a page still to mark removed (its newer record is written), or -1
static uint8_t s_next;          // the page after the newest record: the ring starts here, oldest first
static uint8_t s_booting;       // in ble_store_df_init: no radio yet
static uint32_t s_seq;
static struct ble_npl_callout s_co;
static ble_store_df_stats_t s_st;

// ---- helpers ----

static uint32_t df_crc32(uint32_t c, const uint8_t *p, uint32_t n)
{
    while (n-- > 0)
    {
        c ^= *p++;

        for (int k = 0; k < 8; k++)
        {
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
    }

    return c;
}

static void df_put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void df_put32(uint8_t *p, uint32_t v)
{
    df_put16(p, (uint16_t)v);
    df_put16(p + 2, (uint16_t)(v >> 16));
}

static uint16_t df_get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t df_get32(const uint8_t *p)
{
    return df_get16(p) | ((uint32_t)df_get16(p + 2) << 16);
}

static uint32_t df_page_addr(int page)
{
    return BLE_STORE_DF_BASE + (uint32_t)page * DF_PAGE;
}

static uint8_t *df_payload(void)
{
    return s_c.rec + DF_HDR;
}

static uint16_t df_us_since(uint32_t t0)
{
    uint32_t us = (systick_now() - t0) / (SystemCoreClock / 1000000u);

    return us > 0xFFFFu ? 0xFFFFu : (uint16_t)us;
}

static void df_max(uint16_t *max, uint32_t t0)
{
    uint16_t us = df_us_since(t0);

    if (us > *max)
    {
        *max = us;
    }
}

static df_rc_t df_fail(uint8_t which)
{
    s_st.errors++;
    s_st.last_err = which;

    return DF_ERR;
}

// ---- the radio-quiet gate ----

/*
 * May an operation that keeps interrupts off for `us` start now? The radio must be idle, no LL
 * event waiting, and the LL's next scheduled event at least `us` + the guard away. `idle_only`:
 * without the last condition.
 * NimBLE's timers do not count, because the callouts of the host and the application are timers
 * too: one with a 20 ms period would block every erase (30 ms). A late callout is harmless.
 */
static bool df_quiet(uint32_t us, bool idle_only)
{
    int32_t need = (int32_t)((us * 33u + 999u) / 1000u) + DF_GUARD_TICKS;     // 32768 Hz: ~33 ticks a ms
    uint32_t next;

    if (s_booting != 0)
    {
        return true;
    }

    if (ble_phy_ch592_busy() != 0 || ble_npl_eventq_is_empty(&g_ble_ll_data.ll_evq) == false)
    {
        return false;
    }

    return idle_only == true || ble_ll_sched_next_time(&next) == 0 || (int32_t)(next - os_cputime_get32()) >= need;
}

/*
 * Waits in the caller until an operation of `us` may start; on the NimBLE task the LL's events run
 * meanwhile. After `force_ms` an idle radio is enough; after DF_WAIT_MAX_MS it returns anyway.
 */
static void df_wait_quiet(uint32_t us, uint32_t force_ms)
{
    TickType_t start = xTaskGetTickCount();
    bool waited = false;

    for (;;)
    {
        TickType_t gone = xTaskGetTickCount() - start;
        bool idle_only = gone >= pdMS_TO_TICKS(force_ms);

        if (df_quiet(us, idle_only) == true || gone >= pdMS_TO_TICKS(DF_WAIT_MAX_MS) || ble_npl_os_started() == false)
        {
            if (idle_only == true)
            {
                s_st.forced++;
            }

            return;
        }

        if (waited == false)
        {
            waited = true;
            s_st.deferred++;
        }

        ble_npl_ch592_wait(1);
    }
}

/*
 * For writes and erases, does not wait: DF_OK if quiet, or if a change is older than DF_FORCE_MS
 * and the radio idle; else DF_AGAIN. `background` (an erase that no write needs) never forces.
 */
static df_rc_t df_gate(uint32_t us, bool background)
{
    if (df_quiet(us, false) == true)
    {
        return DF_OK;
    }

    // a change not fully written yet: the record, or the old one's mark
    if (background == false && (s_c.dirty != 0 || s_mark >= 0) &&
        os_cputime_get32() - s_c.dirty_since > os_cputime_usecs_to_ticks(DF_FORCE_MS * 1000u) &&
        df_quiet(us, true) == true)
    {
        s_st.forced++;
        return DF_OK;
    }

    if (background == false)
    {
        s_st.deferred++;
    }

    return DF_AGAIN;
}

// ---- flash operations ----

// A read for NimBLE, in the caller: waits for a quiet radio first
static df_rc_t df_read(uint32_t addr, uint32_t len, uint8_t *out)
{
    uint32_t t0;

    df_wait_quiet(DF_READ_US, DF_READ_FORCE_MS);
    t0 = systick_now();

    if (wch_df_read(addr, len, out) != WCH_DF_OK)
    {
        return df_fail(1);
    }

    df_max(&s_st.read_us_max, t0);
    s_st.reads++;

    return DF_OK;
}

static df_rc_t df_erase(int page, bool background)
{
    uint8_t chk[32];
    uint32_t t0;
    df_rc_t rc = df_gate(DF_ERASE_US, background);

    if (rc != DF_OK)
    {
        return rc;
    }

    t0 = systick_now();
    s_pg[page].state = BLE_STORE_DF_PAGE_BAD;          // until the blank check passes

    if (wch_df_erase(df_page_addr(page)) != WCH_DF_OK)
    {
        return df_fail(3);
    }

    df_max(&s_st.erase_us_max, t0);
    s_st.erases++;

    // blank check, in pieces (interrupts run in between)
    for (uint32_t off = 0; off < DF_PAGE; off += sizeof(chk))
    {
        if (wch_df_read(df_page_addr(page) + off, sizeof(chk), chk) != WCH_DF_OK)
        {
            return df_fail(1);
        }

        for (uint32_t i = 0; i < sizeof(chk); i++)
        {
            if (chk[i] != 0xFF)
            {
                return df_fail(3);
            }
        }
    }

    s_pg[page].state = BLE_STORE_DF_PAGE_FREE;

    return DF_OK;
}

// s_c.rec (n bytes) -> page, then read back
static df_rc_t df_write_record(int page, uint32_t n)
{
    uint8_t chk[32];
    uint32_t t0;
    df_rc_t rc = df_gate(DF_WRITE_US, false);

    if (rc != DF_OK)
    {
        return rc;
    }

    t0 = systick_now();

    if (wch_df_write(df_page_addr(page), n, s_c.rec) != WCH_DF_OK)
    {
        s_pg[page].state = BLE_STORE_DF_PAGE_BAD;
        return df_fail(2);
    }

    df_max(&s_st.write_us_max, t0);
    s_st.writes++;

    for (uint32_t off = 0; off < n; off += sizeof(chk))
    {
        uint32_t k = n - off < sizeof(chk) ? n - off : sizeof(chk);

        if (wch_df_read(df_page_addr(page) + off, k, chk) != WCH_DF_OK || memcmp(chk, s_c.rec + off, k) != 0)
        {
            s_pg[page].state = BLE_STORE_DF_PAGE_BAD;
            return df_fail(2);
        }
    }

    return DF_OK;
}

static df_rc_t df_mark_removed(int page)
{
    static uint8_t zero;        // in RAM, as wch_df_write needs
    uint8_t chk;
    df_rc_t rc = df_gate(DF_WRITE_US, false);

    if (rc != DF_OK)
    {
        return rc;
    }

    zero = DF_ST_REMOVED;
    s_pg[page].state = BLE_STORE_DF_PAGE_DEAD;         // whatever happens next

    if (wch_df_write(df_page_addr(page) + 2, 1, &zero) != WCH_DF_OK ||
        wch_df_read(df_page_addr(page) + 2, 1, &chk) != WCH_DF_OK || chk != DF_ST_REMOVED)
    {
        return df_fail(2);
    }

    s_st.marks++;

    return DF_OK;
}

// ---- keys and CCCDs <-> bytes ----

static void df_sec_pack(uint8_t *p, const struct ble_store_value_sec *s)
{
    p[0] = s->key_size;
    df_put16(p + 1, s->ediv);
    df_put32(p + 3, (uint32_t)s->rand_num);
    df_put32(p + 7, (uint32_t)(s->rand_num >> 32));
    memcpy(p + 11, s->ltk, 16);
    memcpy(p + 27, s->irk, 16);
    memcpy(p + 43, s->csrk, 16);
    p[59] = (uint8_t)(s->ltk_present | (s->irk_present << 1) | (s->csrk_present << 2) | (s->authenticated << 3) | (s->sc << 4));
}

static void df_sec_unpack(const uint8_t *p, const ble_addr_t *peer, struct ble_store_value_sec *s)
{
    memset(s, 0, sizeof(*s));
    s->peer_addr = *peer;
    s->key_size = p[0];
    s->ediv = df_get16(p + 1);
    s->rand_num = df_get32(p + 3) | ((uint64_t)df_get32(p + 7) << 32);
    memcpy(s->ltk, p + 11, 16);
    memcpy(s->irk, p + 27, 16);
    memcpy(s->csrk, p + 43, 16);
    s->ltk_present = p[59] & 1u;
    s->irk_present = (p[59] >> 1) & 1u;
    s->csrk_present = (p[59] >> 2) & 1u;
    s->authenticated = (p[59] >> 3) & 1u;
    s->sc = (p[59] >> 4) & 1u;
}

static void df_cccd_unpack(const uint8_t *p, const ble_addr_t *peer, struct ble_store_value_cccd *c)
{
    memset(c, 0, sizeof(*c));
    c->peer_addr = *peer;
    c->chr_val_handle = df_get16(p);
    c->flags = df_get16(p + 2);
    c->value_changed = p[4] & 1u;
}

// ---- the bonds, as NimBLE sees them ----

/*
 * Bond number n in store order: oldest first, along the ring from s_next. The bond in the cache
 * replaces its page's copy and stands where that page is; a new one comes last.
 */

typedef struct
{
    bool cached;                // in s_c.rec, else in flash at `page`
    int page;
    uint8_t has;
    uint8_t ncccd;
    ble_addr_t addr;

}df_bond_t;

static bool df_cache_empty(void)
{
    const uint8_t *p = df_payload();

    return p[DF_P_HAS] == 0 && p[DF_P_NCCCD] == 0;
}

static void df_bond_from_cache(df_bond_t *b)
{
    const uint8_t *p = df_payload();

    b->cached = true;
    b->page = s_c.page;
    b->has = p[DF_P_HAS];
    b->ncccd = p[DF_P_NCCCD];
    b->addr.type = p[DF_P_TYPE];
    memcpy(b->addr.val, p + DF_P_ADDR, 6);
}

static bool df_bond_at(int n, df_bond_t *b)
{
    for (int k = 0; k < DF_PAGES; k++)
    {
        int page = (s_next + k) % DF_PAGES;

        if (s_c.used != 0 && s_c.page == page)
        {
            if (df_cache_empty() == true)
            {
                continue;
            }

            if (n-- == 0)
            {
                df_bond_from_cache(b);
                return true;
            }

            continue;
        }

        if (s_pg[page].state != BLE_STORE_DF_PAGE_VALID)
        {
            continue;
        }

        if (n-- == 0)
        {
            b->cached = false;
            b->page = page;
            b->has = s_pg[page].has;
            b->ncccd = s_pg[page].ncccd;
            b->addr = s_pg[page].addr;
            return true;
        }
    }

    if (s_c.used != 0 && s_c.page < 0 && df_cache_empty() == false && n == 0)
    {
        df_bond_from_cache(b);
        return true;
    }

    return false;
}

static int df_bond_count(void)
{
    df_bond_t b;
    int n = 0;

    while (df_bond_at(n, &b) == true)
    {
        n++;
    }

    return n;
}

// The bond of `peer` (its index in store order), or -1
static int df_bond_find(const ble_addr_t *peer, df_bond_t *b)
{
    for (int n = 0; df_bond_at(n, b) == true; n++)
    {
        if (ble_addr_cmp(&b->addr, peer) == 0)
        {
            return n;
        }
    }

    return -1;
}

// Bytes of a bond's payload: from the cache, or read from its page
static df_rc_t df_bond_read(const df_bond_t *b, uint32_t off, uint32_t len, uint8_t *out)
{
    if (b->cached == true)
    {
        memcpy(out, df_payload() + off, len);
        return DF_OK;
    }

    return df_read(df_page_addr(b->page) + DF_HDR + off, len, out);
}

// ---- the cache: the bond being changed ----

static df_rc_t df_flush_sync(void);

// Loads the bond of `peer` into the cache. `create`: a new one if there is none. 0 or a BLE_HS_* code.
static int df_cache_get(const ble_addr_t *peer, bool create)
{
    df_bond_t b;
    uint8_t *p = df_payload();

    if (s_c.used != 0)
    {
        ble_addr_t cur;

        cur.type = p[DF_P_TYPE];
        memcpy(cur.val, p + DF_P_ADDR, 6);

        if (ble_addr_cmp(&cur, peer) == 0)
        {
            return 0;
        }

        /*
         * Another bond is in the cache: write it first. If the radio is never quiet, this
         * operation fails and the change stays for the callout. After a flash error that change
         * is lost (counted in the statistics) and this operation goes on.
         */
        if (s_c.dirty != 0)
        {
            df_rc_t rc = df_flush_sync();

            if (rc == DF_AGAIN)
            {
                return BLE_HS_EOS;
            }
        }

        s_c.used = 0;
        s_c.dirty = 0;
    }

    if (df_bond_find(peer, &b) >= 0)
    {
        uint32_t len = DF_P_CCCD + DF_CCCD_LEN * (uint32_t)b.ncccd;

        if (df_read(df_page_addr(b.page) + DF_HDR, len, p) != DF_OK)
        {
            return BLE_HS_EOS;
        }

        memset(p + len, 0, DF_PAYLOAD_MAX - len);
        s_c.page = (int8_t)b.page;
    }
    else
    {
        if (create == false)
        {
            return BLE_HS_ENOENT;
        }

        if (df_bond_count() >= DF_MAX_BONDS)
        {
            s_st.full++;
            return BLE_HS_ESTORE_CAP;
        }

        memset(p, 0, DF_PAYLOAD_MAX);
        p[DF_P_TYPE] = peer->type;
        memcpy(p + DF_P_ADDR, peer->val, 6);
        s_c.page = -1;
    }

    s_c.used = 1;
    s_c.dirty = 0;

    return 0;
}

static void df_cache_changed(void)
{
    if (s_c.dirty == 0)
    {
        // the age of the oldest change not fully written; a pending mark keeps its own (df_gate)
        if (s_mark < 0)
        {
            s_c.dirty_since = os_cputime_get32();
        }

        s_c.dirty = 1;
    }

    if (ble_npl_os_started() == true)
    {
        ble_npl_callout_reset(&s_co, ble_npl_time_ms_to_ticks32(DF_SYNC_DELAY_MS));
    }
}

static int df_page_find(uint8_t state)
{
    for (int k = 0; k < DF_PAGES; k++)
    {
        int page = (s_next + k) % DF_PAGES;

        if (s_pg[page].state == state)
        {
            return page;
        }
    }

    return -1;
}

/*
 * One step towards "the flash holds the cache": the pending mark first, then the write, which
 * leaves the old page to mark. DF_AGAIN: the radio was not quiet, call again later. Every step can
 * be repeated.
 */
static df_rc_t df_flush_step(void)
{
    uint8_t *p = df_payload();
    df_rc_t rc;
    uint32_t len;
    uint32_t crc;
    int page;

    if (s_mark >= 0)
    {
        rc = df_mark_removed(s_mark);

        if (rc == DF_AGAIN)
        {
            return rc;
        }

        s_mark = -1;                // DF_ERR is counted; the page stays DEAD
    }

    if (s_c.used == 0 || s_c.dirty == 0)
    {
        return DF_OK;
    }

    if (df_cache_empty() == true)
    {
        // nothing left of the bond: its old record leaves the index here, the flash by the mark
        s_mark = s_c.page;

        if (s_mark >= 0)
        {
            s_pg[s_mark].state = BLE_STORE_DF_PAGE_DEAD;
        }

        s_c.page = -1;
        s_c.dirty = 0;
        s_c.used = 0;
        return s_mark >= 0 ? df_flush_step() : DF_OK;
    }

    len = DF_P_CCCD + DF_CCCD_LEN * (uint32_t)p[DF_P_NCCCD];
    crc = ~df_crc32(0xFFFFFFFFu, p, len);
    s_c.rec[0] = 'B';
    s_c.rec[1] = 'D';
    s_c.rec[2] = DF_ST_VALID;
    s_c.rec[3] = DF_FORMAT;
    df_put32(s_c.rec + 4, s_seq + 1);
    df_put16(s_c.rec + 8, (uint16_t)len);
    df_put16(s_c.rec + 10, 0xFFFF);
    df_put32(s_c.rec + 12, crc);

    // until a write succeeds or no page is left: one that fails its erase, write or verify becomes BAD
    do
    {
        rc = DF_OK;
        page = df_page_find(BLE_STORE_DF_PAGE_FREE);

        if (page < 0)
        {
            page = df_page_find(BLE_STORE_DF_PAGE_DEAD);

            if (page < 0)
            {
                return df_fail(2);
            }

            rc = df_erase(page, false);
        }

        if (rc == DF_OK)
        {
            rc = df_write_record(page, DF_HDR + len);
        }
    } while (rc == DF_ERR);

    if (rc != DF_OK)
    {
        return rc;
    }

    s_seq++;
    s_pg[page].state = BLE_STORE_DF_PAGE_VALID;
    s_pg[page].has = p[DF_P_HAS];
    s_pg[page].ncccd = p[DF_P_NCCCD];
    s_pg[page].addr.type = p[DF_P_TYPE];
    memcpy(s_pg[page].addr.val, p + DF_P_ADDR, 6);
    s_next = (uint8_t)((page + 1) % DF_PAGES);
    s_mark = s_c.page;              // the old record: out of the index here, marked next

    if (s_mark >= 0)
    {
        s_pg[s_mark].state = BLE_STORE_DF_PAGE_DEAD;
    }

    s_c.page = (int8_t)page;
    s_c.dirty = 0;

    return s_mark >= 0 ? df_flush_step() : DF_OK;
}

/*
 * Flushes in the caller, which needs the cache for another bond, and waits until it is written.
 * Once the change is DF_FORCE_MS old, an idle radio is enough. Gives up after DF_WAIT_MAX_MS
 * (DF_AGAIN): the change stays in the cache for the callout, and the caller's operation fails.
 */
static df_rc_t df_flush_sync(void)
{
    TickType_t start = xTaskGetTickCount();
    df_rc_t rc;

    while ((rc = df_flush_step()) == DF_AGAIN)
    {
        if (xTaskGetTickCount() - start > pdMS_TO_TICKS(DF_WAIT_MAX_MS) || ble_npl_os_started() == false)
        {
            return DF_AGAIN;
        }

        ble_npl_ch592_wait(1);
    }

    return rc;
}

// The callout, on the NimBLE task: writes the change, then erases one removed page per run
static void df_callout(struct ble_npl_event *ev)
{
    df_rc_t rc;

    (void)ev;
    ble_hs_lock();
    rc = df_flush_step();

    if (rc == DF_AGAIN)
    {
        ble_hs_unlock();
        ble_npl_callout_reset(&s_co, ble_npl_time_ms_to_ticks32(DF_RETRY_MS));
        return;
    }

    for (int page = 0; page < DF_PAGES; page++)
    {
        if (s_pg[page].state == BLE_STORE_DF_PAGE_DEAD && page != s_mark)
        {
            rc = df_erase(page, true);
            ble_hs_unlock();
            ble_npl_callout_reset(&s_co, ble_npl_time_ms_to_ticks32(rc == DF_AGAIN ? DF_BG_ERASE_MS : DF_RETRY_MS));
            return;
        }
    }

    ble_hs_unlock();
}

// ---- NimBLE's callbacks (ble_hs_cfg.store_*_cb) ----

static int df_read_sec(int type, const struct ble_store_key_sec *key, struct ble_store_value_sec *value)
{
    uint8_t bit = type == BLE_STORE_OBJ_TYPE_OUR_SEC ? DF_HAS_OUR : DF_HAS_PEER;
    uint32_t off = type == BLE_STORE_OBJ_TYPE_OUR_SEC ? DF_P_OUR : DF_P_PEER;
    bool any = ble_addr_cmp(&key->peer_addr, BLE_ADDR_ANY) == 0;
    uint8_t buf[DF_SEC_LEN];
    int skip = key->idx;
    df_bond_t b;

    // as ble_store_config: with a peer address, only idx 0
    if (any == false && key->idx != 0)
    {
        return BLE_HS_ENOENT;
    }

    for (int n = 0; df_bond_at(n, &b) == true; n++)
    {
        if ((b.has & bit) == 0 || (any == false && ble_addr_cmp(&b.addr, &key->peer_addr) != 0))
        {
            continue;
        }

        if (skip-- > 0)
        {
            continue;
        }

        if (df_bond_read(&b, off, DF_SEC_LEN, buf) != DF_OK)
        {
            return BLE_HS_EOS;
        }

        df_sec_unpack(buf, &b.addr, value);
        return 0;
    }

    return BLE_HS_ENOENT;
}

// Finds the CCCD matching `key`: its bond, slot and bytes. 0, BLE_HS_ENOENT or BLE_HS_EOS.
static int df_find_cccd(const struct ble_store_key_cccd *key, df_bond_t *b, int *slot, uint8_t entry[DF_CCCD_LEN])
{
    bool any = ble_addr_cmp(&key->peer_addr, BLE_ADDR_ANY) == 0;
    uint8_t list[DF_CCCD_LEN * BLE_STORE_DF_CCCDS];
    int skip = key->idx;

    for (int n = 0; df_bond_at(n, b) == true; n++)
    {
        uint8_t cnt = b->ncccd > BLE_STORE_DF_CCCDS ? BLE_STORE_DF_CCCDS : b->ncccd;

        if (cnt == 0 || (any == false && ble_addr_cmp(&b->addr, &key->peer_addr) != 0))
        {
            continue;
        }

        if (df_bond_read(b, DF_P_CCCD, DF_CCCD_LEN * (uint32_t)cnt, list) != DF_OK)
        {
            return BLE_HS_EOS;
        }

        for (int i = 0; i < cnt; i++)
        {
            const uint8_t *e = list + DF_CCCD_LEN * i;

            if (key->chr_val_handle != 0 && df_get16(e) != key->chr_val_handle)
            {
                continue;
            }

            if (skip-- > 0)
            {
                continue;
            }

            *slot = i;
            memcpy(entry, e, DF_CCCD_LEN);
            return 0;
        }
    }

    return BLE_HS_ENOENT;
}

static int df_read_cb(int type, const union ble_store_key *key, union ble_store_value *value)
{
    switch (type)
    {
        case BLE_STORE_OBJ_TYPE_OUR_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_SEC:
            return df_read_sec(type, &key->sec, &value->sec);

        case BLE_STORE_OBJ_TYPE_CCCD:
        {
            uint8_t e[DF_CCCD_LEN];
            df_bond_t b;
            int slot;
            int rc = df_find_cccd(&key->cccd, &b, &slot, e);

            if (rc == 0)
            {
                df_cccd_unpack(e, &b.addr, &value->cccd);
            }

            return rc;
        }

        default:
            return BLE_HS_ENOTSUP;
    }
}

static int df_write_cb(int type, const union ble_store_value *val)
{
    uint8_t *p = df_payload();
    int rc;

    switch (type)
    {
        case BLE_STORE_OBJ_TYPE_OUR_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_SEC:
            rc = df_cache_get(&val->sec.peer_addr, true);

            if (rc != 0)
            {
                return rc;
            }

        {
            uint8_t bit = type == BLE_STORE_OBJ_TYPE_OUR_SEC ? DF_HAS_OUR : DF_HAS_PEER;
            uint8_t *dst = p + (bit == DF_HAS_OUR ? DF_P_OUR : DF_P_PEER);
            uint8_t sec[DF_SEC_LEN];

            df_sec_pack(sec, &val->sec);

            // the same keys again: nothing to write (flash wear)
            if ((p[DF_P_HAS] & bit) != 0 && memcmp(dst, sec, DF_SEC_LEN) == 0)
            {
                return 0;
            }

            memcpy(dst, sec, DF_SEC_LEN);
            p[DF_P_HAS] |= bit;
            df_cache_changed();
            return 0;
        }

        case BLE_STORE_OBJ_TYPE_CCCD:
        {
            uint8_t *e = NULL;
            uint8_t n;

            rc = df_cache_get(&val->cccd.peer_addr, true);

            if (rc != 0)
            {
                return rc;
            }

            n = p[DF_P_NCCCD];

            for (int i = 0; i < n; i++)
            {
                if (df_get16(p + DF_P_CCCD + DF_CCCD_LEN * i) == val->cccd.chr_val_handle)
                {
                    e = p + DF_P_CCCD + DF_CCCD_LEN * i;
                }
            }

            if (e == NULL)
            {
                if (n >= BLE_STORE_DF_CCCDS)
                {
                    s_st.full++;
                    return BLE_HS_ESTORE_CAP;
                }

                e = p + DF_P_CCCD + DF_CCCD_LEN * n;
                p[DF_P_NCCCD] = (uint8_t)(n + 1);
            }
            else if (df_get16(e + 2) == val->cccd.flags && e[4] == val->cccd.value_changed)
            {
                return 0;           // unchanged: nothing to write
            }

            df_put16(e, val->cccd.chr_val_handle);
            df_put16(e + 2, val->cccd.flags);
            e[4] = val->cccd.value_changed;
            df_cache_changed();
            return 0;
        }

        default:
            return BLE_HS_ENOTSUP;
    }
}

static int df_delete_cb(int type, const union ble_store_key *key)
{
    uint8_t *p = df_payload();
    union ble_store_value v;
    df_bond_t b;
    int rc;

    switch (type)
    {
        case BLE_STORE_OBJ_TYPE_OUR_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_SEC:
        {
            uint8_t bit = type == BLE_STORE_OBJ_TYPE_OUR_SEC ? DF_HAS_OUR : DF_HAS_PEER;

            // which bond: the key may be BLE_ADDR_ANY with an index
            rc = df_read_sec(type, &key->sec, &v.sec);

            if (rc != 0)
            {
                return rc;
            }

            rc = df_cache_get(&v.sec.peer_addr, false);

            if (rc != 0)
            {
                return rc;
            }

            memset(p + (bit == DF_HAS_OUR ? DF_P_OUR : DF_P_PEER), 0, DF_SEC_LEN);
            p[DF_P_HAS] &= (uint8_t)~bit;
            df_cache_changed();

            /*
             * Take the peer's IRK out of the controller's resolving list. NimBLE does that only in
             * ble_gap_unpair(); without this, any other deletion would leave the entry and its
             * slot taken until the next boot. ble_gap_preempt() takes the host lock again, which
             * is held here: the port's mutex is recursive (BLE_HS_DEBUG must be 0).
             */
            if (type == BLE_STORE_OBJ_TYPE_PEER_SEC && v.sec.irk_present)
            {
                (void)ble_hs_pvcy_remove_entry(v.sec.peer_addr.type, v.sec.peer_addr.val);
            }

            return 0;
        }

        case BLE_STORE_OBJ_TYPE_CCCD:
        {
            uint8_t e[DF_CCCD_LEN];
            int slot;
            uint8_t n;

            rc = df_find_cccd(&key->cccd, &b, &slot, e);

            if (rc != 0)
            {
                return rc;
            }

            rc = df_cache_get(&b.addr, false);

            if (rc != 0)
            {
                return rc;
            }

            n = p[DF_P_NCCCD];

            if (slot >= n)
            {
                return BLE_HS_ENOENT;
            }

            memmove(p + DF_P_CCCD + DF_CCCD_LEN * slot, p + DF_P_CCCD + DF_CCCD_LEN * (slot + 1), DF_CCCD_LEN * (uint32_t)(n - 1 - slot));
            memset(p + DF_P_CCCD + DF_CCCD_LEN * (n - 1), 0, DF_CCCD_LEN);
            p[DF_P_NCCCD] = (uint8_t)(n - 1);
            df_cache_changed();
            return 0;
        }

        default:
            return BLE_HS_ENOTSUP;
    }
}

// ---- boot: the index ----

// Scans a page at boot: fills s_pg[page], and *seq if it holds a valid header
static void df_scan_page(int page, uint32_t *seq)
{
    uint8_t buf[32];
    uint32_t base = df_page_addr(page);
    uint32_t len;
    uint32_t crc = 0xFFFFFFFFu;
    bool blank = true;

    s_pg[page].state = BLE_STORE_DF_PAGE_DEAD;

    if (wch_df_read(base, DF_HDR, buf) != WCH_DF_OK)
    {
        (void)df_fail(1);
        return;
    }

    for (int i = 0; i < DF_HDR; i++)
    {
        blank = blank && buf[i] == 0xFF;
    }

    if (blank == true)
    {
        // check the rest of the page too: an interrupted erase can leave anything there
        for (uint32_t off = DF_HDR; off < DF_PAGE && blank == true; off += sizeof(buf))
        {
            // the last piece stops at the page's end
            uint32_t k = DF_PAGE - off < sizeof(buf) ? DF_PAGE - off : sizeof(buf);

            if (wch_df_read(base + off, k, buf) != WCH_DF_OK)
            {
                (void)df_fail(1);
                return;
            }

            for (uint32_t i = 0; i < k; i++)
            {
                blank = blank && buf[i] == 0xFF;
            }
        }

        if (blank == true)
        {
            s_pg[page].state = BLE_STORE_DF_PAGE_FREE;
            return;
        }

        s_st.boot_bad++;
        return;
    }

    len = df_get16(buf + 8);

    if (buf[0] != 'B' || buf[1] != 'D' || buf[3] != DF_FORMAT || buf[2] != DF_ST_VALID ||
        len < DF_P_CCCD || len > DF_PAYLOAD_MAX || (len - DF_P_CCCD) % DF_CCCD_LEN != 0)
    {
        if (buf[2] != DF_ST_REMOVED)
        {
            s_st.boot_bad++;        // another format, or damaged
        }

        return;
    }

    *seq = df_get32(buf + 4);

    {
        uint32_t want = df_get32(buf + 12);

        for (uint32_t off = 0; off < len; off += sizeof(buf))
        {
            uint32_t k = len - off < sizeof(buf) ? len - off : sizeof(buf);

            if (wch_df_read(base + DF_HDR + off, k, buf) != WCH_DF_OK)
            {
                (void)df_fail(1);
                return;
            }

            if (off == 0)
            {
                s_pg[page].addr.type = buf[DF_P_TYPE];
                memcpy(s_pg[page].addr.val, buf + DF_P_ADDR, 6);
                s_pg[page].has = buf[DF_P_HAS];
            }

            if (off <= DF_P_NCCCD && DF_P_NCCCD < off + k)
            {
                s_pg[page].ncccd = buf[DF_P_NCCCD - off];
            }

            crc = df_crc32(crc, buf, k);
        }

        if (~crc != want || s_pg[page].ncccd != (len - DF_P_CCCD) / DF_CCCD_LEN)
        {
            s_st.boot_bad++;
            return;
        }
    }

    s_pg[page].state = BLE_STORE_DF_PAGE_VALID;
}

int ble_store_df_init(void)
{
    uint32_t seq[DF_PAGES];
    int newest = -1;

    memset(s_pg, 0, sizeof(s_pg));
    memset(&s_c, 0, sizeof(s_c));
    memset(&s_st, 0, sizeof(s_st));
    s_c.page = -1;
    s_mark = -1;
    s_seq = 0;
    s_booting = 1;

    for (int page = 0; page < DF_PAGES; page++)
    {
        seq[page] = 0;
        df_scan_page(page, &seq[page]);
    }

    // one record per peer: the newest
    for (int p = 0; p < DF_PAGES; p++)
    {
        for (int q = 0; q < DF_PAGES && s_pg[p].state == BLE_STORE_DF_PAGE_VALID; q++)
        {
            if (q != p && s_pg[q].state == BLE_STORE_DF_PAGE_VALID && ble_addr_cmp(&s_pg[q].addr, &s_pg[p].addr) == 0 &&
                (int32_t)(seq[q] - seq[p]) > 0)
            {
                s_pg[p].state = BLE_STORE_DF_PAGE_DEAD;
                s_st.boot_dups++;
            }
        }
    }

    for (int page = 0; page < DF_PAGES; page++)
    {
        if (s_pg[page].state == BLE_STORE_DF_PAGE_VALID)
        {
            s_st.loaded++;

            if (newest < 0 || (int32_t)(seq[page] - s_seq) > 0)
            {
                s_seq = seq[page];
                newest = page;
            }
        }
    }

    s_next = (uint8_t)(newest < 0 ? 0 : (newest + 1) % DF_PAGES);

    // more bonds than BLE_STORE_MAX_BONDS (a build with a smaller limit): the oldest go
    while (df_bond_count() > DF_MAX_BONDS)
    {
        df_bond_t b;

        (void)df_bond_at(0, &b);
        s_pg[b.page].state = BLE_STORE_DF_PAGE_DEAD;
    }

    // no radio yet: erase the dead pages now (one that fails becomes BAD)
    for (int page = 0; page < DF_PAGES; page++)
    {
        if (s_pg[page].state == BLE_STORE_DF_PAGE_DEAD)
        {
            (void)df_erase(page, true);
        }
    }

    s_booting = 0;

    ble_npl_callout_init(&s_co, nimble_port_get_dflt_eventq(), df_callout, NULL);

    ble_hs_cfg.store_read_cb = df_read_cb;
    ble_hs_cfg.store_write_cb = df_write_cb;
    ble_hs_cfg.store_delete_cb = df_delete_cb;

    return s_st.errors != 0 ? (int)s_st.last_err : 0;
}

// ---- the store full: the status callbacks ----

int ble_store_df_status_refuse(struct ble_store_status_event *event, void *arg)
{
    struct ble_gap_conn_desc desc;
    df_bond_t b;

    (void)arg;

    switch (event->event_code)
    {
        case BLE_STORE_EVENT_FULL:
            /*
             * NimBLE asks at a pairing request (ble_sm.c); nonzero refuses it. A peer that has a
             * bond replaces its own (BLE_GAP_EVENT_REPEAT_PAIRING comes after this), so it may.
             */
            if (ble_gap_conn_find(event->full.conn_handle, &desc) == 0 && df_bond_find(&desc.peer_id_addr, &b) >= 0)
            {
                return 0;
            }

            s_st.refused++;
            return BLE_HS_ESTORE_CAP;

        case BLE_STORE_EVENT_OVERFLOW:
            return BLE_HS_ESTORE_CAP;

        default:
            return BLE_HS_EUNKNOWN;
    }
}

int ble_store_df_status_drop_oldest(struct ble_store_status_event *event, void *arg)
{
    const ble_addr_t *keep = NULL;
    struct ble_gap_conn_desc desc;
    df_bond_t b;

    (void)arg;

    if (event->event_code == BLE_STORE_EVENT_FULL)
    {
        return 0;                       // go on: an overflow makes room
    }

    if (event->event_code != BLE_STORE_EVENT_OVERFLOW)
    {
        return BLE_HS_EUNKNOWN;
    }

    switch (event->overflow.obj_type)
    {
        case BLE_STORE_OBJ_TYPE_OUR_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_SEC:
            break;

        case BLE_STORE_OBJ_TYPE_CCCD:
            keep = &event->overflow.value->cccd.peer_addr;

            // the peer has a bond, so its own CCCD slots are full: another bond makes no room
            if (df_bond_find(keep, &b) >= 0)
            {
                return BLE_HS_ESTORE_CAP;
            }

            break;

        default:
            return BLE_HS_EUNKNOWN;
    }

    // store order is oldest first (df_bond_at)
    for (int n = 0; df_bond_at(n, &b) == true; n++)
    {
        if (keep != NULL && ble_addr_cmp(&b.addr, keep) == 0)
        {
            continue;
        }

        if (ble_gap_conn_find_by_addr(&b.addr, &desc) == 0)
        {
            (void)ble_gap_terminate(desc.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }

        return ble_store_util_delete_peer(&b.addr);
    }

    return BLE_HS_ENOENT;
}

const ble_store_df_stats_t *ble_store_df_get_stats(void)
{
    s_st.pages = DF_PAGES;
    s_st.valid = 0;
    s_st.free = 0;
    s_st.dead = 0;

    for (int page = 0; page < DF_PAGES; page++)
    {
        s_st.valid += s_pg[page].state == BLE_STORE_DF_PAGE_VALID;
        s_st.free += s_pg[page].state == BLE_STORE_DF_PAGE_FREE;
        s_st.dead += s_pg[page].state == BLE_STORE_DF_PAGE_DEAD;
    }

    s_st.bonds = (uint8_t)df_bond_count();

    {
        const wch_df_timing_t *t = wch_df_get_timing();

        s_st.off_read_us_max = t->read_us_max;
        s_st.off_write_us_max = t->write_us_max;
        s_st.off_erase_us_max = t->erase_us_max;
        s_st.ovl_us_max = t->ovl_us_max;
    }
    s_st.pending = s_c.dirty != 0 || s_mark >= 0;
    s_st.seq = s_seq;

    return &s_st;
}
