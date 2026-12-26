// app_ble.c: GAP (advertising, connections, pairing) and the sensor services (app_ble.h)

#include "app_ble.h"

#include <assert.h>
#include <string.h>

#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_store.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "nimble/nimble_port.h"

#include "ch592_port.h"
#include "ble_store_df.h"
#include "nimble_malloc.h"
#include "ota.h"

#include "sensor.h"
#include "soft_rtc.h"

// Bluetooth Assigned Numbers
#define APP_BLE_SVC_BATTERY         0x180F
#define APP_BLE_SVC_ENV_SENSING     0x181A
#define APP_BLE_CHR_BATTERY_LEVEL   0x2A19
#define APP_BLE_CHR_TEMPERATURE     0x2A6E
#define APP_BLE_SVC_CURRENT_TIME    0x1805
#define APP_BLE_CHR_CURRENT_TIME    0x2A2B

/*
 * Random static address (the two top bits set), least significant byte first: C5:92:4E:52:54:01.
 * Used only if the chip has no factory MAC address (main.c). All such boards share it, so a product
 * without factory addresses needs a unique one per device.
 */
static const uint8_t app_ble_random_addr[6] = { 0x01, 0x54, 0x52, 0x4E, 0x92, 0xC5 };

static uint8_t app_ble_own_addr_type;

// The last measured values, returned by reads. Used only on the NimBLE task.
static uint8_t app_ble_battery_pct;
static int16_t app_ble_temp_centi;

// The value handles, set by NimBLE in ble_gatts_start()
static uint16_t app_ble_battery_handle;
static uint16_t app_ble_temp_handle;

/*
 * The measurement timer. A callout's event goes to NimBLE's host queue, so app_ble_measure() runs
 * on the NimBLE task.
 */
static struct ble_npl_callout app_ble_measure_co;

static void app_ble_adv_start(void);

// ---- service: sensors ----

// Reads and notifications return the last measured value; only the timer uses the ADC
static int app_ble_battery_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    return os_mbuf_append(ctxt->om, &app_ble_battery_pct, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int app_ble_temp_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t v[2];

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    // little endian, as the characteristic requires
    v[0] = (uint8_t)((uint16_t)app_ble_temp_centi & 0xFF);
    v[1] = (uint8_t)((uint16_t)app_ble_temp_centi >> 8);

    return os_mbuf_append(ctxt->om, v, 2) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/*
 * Current Time, 10 bytes: year (uint16, little endian), month, day, hours, minutes, seconds, day of
 * week (1 = Monday), 1/256 s, adjust reason. A write sets the clock (soft_rtc.h); its day of week
 * and adjust reason are ignored. A read returns zeros until then. The application reads the same
 * clock with soft_rtc_get_ms().
 */
static int app_ble_time_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t v[10] = { 0 };
    soft_rtc_tm_t tm;
    uint16_t len;

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        if (OS_MBUF_PKTLEN(ctxt->om) != sizeof(v) || ble_hs_mbuf_to_flat(ctxt->om, v, sizeof(v), &len) != 0)
        {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        tm.year = (uint16_t)(v[0] | (v[1] << 8));
        tm.month = v[2];
        tm.day = v[3];
        tm.hours = v[4];
        tm.minutes = v[5];
        tm.seconds = v[6];

        if (tm.year < 1970 || tm.year > 2105 || tm.month < 1 || tm.month > 12 || tm.day < 1 || tm.day > 31 ||
            tm.hours > 23 || tm.minutes > 59 || tm.seconds > 59)
        {
            return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
        }

        soft_rtc_set_ms((uint64_t)soft_rtc_from_tm(&tm) * 1000u + (uint64_t)v[8] * 1000u / 256u);

        return 0;
    }

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    {
        uint64_t ms = soft_rtc_get_ms();

        if (ms != 0)
        {
            soft_rtc_to_tm((uint32_t)(ms / 1000u), &tm);
            v[0] = (uint8_t)(tm.year & 0xFF);
            v[1] = (uint8_t)(tm.year >> 8);
            v[2] = tm.month;
            v[3] = tm.day;
            v[4] = tm.hours;
            v[5] = tm.minutes;
            v[6] = tm.seconds;
            v[7] = tm.weekday;
            v[8] = (uint8_t)(ms % 1000u * 256u / 1000u);
        }
    }

    return os_mbuf_append(ctxt->om, v, sizeof(v)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/*
 * Measures once after sync and then every APP_SENSOR_PERIOD_MS.
 *
 * ble_gatts_chr_updated() notifies a connected central that has subscribed. The notification is
 * sent shortly after, with the value that the access callback returns at that time. Without a free
 * buffer it is dropped, and the next change sends the current value. For a bonded central that has
 * subscribed, NimBLE also marks the change in the bond store and notifies it after the next
 * encrypted reconnect. This costs one DataFlash write at the first change after a reconnect and one
 * at the reconnect, not one per change.
 */
static void app_ble_measure(struct ble_npl_event *ev)
{
    int16_t temp = sensor_temperature_centi();
    uint8_t pct = sensor_battery_percent(sensor_supply_mv());

    (void)ev;

    // during a host reset the connections are going away; only the values are updated
    if (temp != app_ble_temp_centi)
    {
        app_ble_temp_centi = temp;

        if (ble_hs_synced() != 0)
        {
            ble_gatts_chr_updated(app_ble_temp_handle);
        }
    }

    if (pct != app_ble_battery_pct)
    {
        app_ble_battery_pct = pct;

        if (ble_hs_synced() != 0)
        {
            ble_gatts_chr_updated(app_ble_battery_handle);
        }
    }

    (void)ble_npl_callout_reset(&app_ble_measure_co, ble_npl_time_ms_to_ticks32(APP_SENSOR_PERIOD_MS));
}

/*
 * const keeps the service and characteristic arrays in flash; descriptor arrays and
 * BLE_UUID16_DECLARE() items are in RAM. ble_gatts_start() builds NimBLE's own table from these and
 * from ota.c's in a fixed arena (nimble_malloc.c): 20 B per attribute, 8 B more per CCCD. This
 * table: 12 attributes, 3 CCCDs. If the arena is too small, the board resets at every start: raise
 * NIMBLE_ARENA_SIZE in project.toml. A bond holds up to BLE_STORE_DF_CCCDS (4) subscriptions, GATT's
 * Service Changed included.
 */
static const struct ble_gatt_svc_def app_ble_svcs[] =
{
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(APP_BLE_SVC_BATTERY),
        .characteristics = (const struct ble_gatt_chr_def[])
        {
            {
                // NimBLE adds the CCCD (0x2902) because of BLE_GATT_CHR_F_NOTIFY
                .uuid = BLE_UUID16_DECLARE(APP_BLE_CHR_BATTERY_LEVEL),
                .access_cb = app_ble_battery_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &app_ble_battery_handle,
            },
            {
                0,
            },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(APP_BLE_SVC_ENV_SENSING),
        .characteristics = (const struct ble_gatt_chr_def[])
        {
            {
                .uuid = BLE_UUID16_DECLARE(APP_BLE_CHR_TEMPERATURE),
                .access_cb = app_ble_temp_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &app_ble_temp_handle,
            },
            {
                0,
            },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(APP_BLE_SVC_CURRENT_TIME),
        .characteristics = (const struct ble_gatt_chr_def[])
        {
            {
                // the service requires notify; nothing sends one, because the only central sets the time
                .uuid = BLE_UUID16_DECLARE(APP_BLE_CHR_CURRENT_TIME),
                .access_cb = app_ble_time_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                0,
            },
        },
    },
    {
        0,
    },
};

// ---- GAP ----

static int app_ble_gap_event(struct ble_gap_event *event, void *arg)
{
    struct ble_gap_conn_desc desc;

    (void)arg;

    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:
            // advertising stops at a connection; start it again if the connection failed
            if (event->connect.status != 0)
            {
                app_ble_adv_start();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            app_ble_adv_start();
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            /*
             * With BLE_HS_FOREVER this comes at a host reset, after which app_ble_on_sync() starts
             * advertising again, or when the host has to change the controller's resolving list (a
             * bond deleted while advertising).
             */
            if (event->adv_complete.reason == BLE_HS_EPREEMPTED)
            {
                app_ble_adv_start();
            }
            break;

        case BLE_GAP_EVENT_REPEAT_PAIRING:
            /*
             * A bonded central has lost its keys and pairs again: delete the old bond and go on.
             * Not with ble_gap_unpair(), which ends the connection.
             */
            if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0)
            {
                (void)ble_store_util_delete_peer(&desc.peer_id_addr);
            }
            return BLE_GAP_REPEAT_PAIRING_RETRY;

        default:
            break;
    }

    return 0;
}

static const ble_uuid16_t app_ble_adv_uuids[] =
{
    BLE_UUID16_INIT(APP_BLE_SVC_BATTERY),
    BLE_UUID16_INIT(APP_BLE_SVC_ENV_SENSING),
};

static void app_ble_adv_start(void)
{
    struct ble_hs_adv_fields f;
    struct ble_gap_adv_params p;
    const char *name = ble_svc_gap_device_name();
    int rc;

    /*
     * During a host reset NimBLE also reports the end of the connection and of advertising;
     * app_ble_on_sync() starts advertising afterwards.
     */
    if (ble_hs_synced() == 0 || ble_gap_adv_active() != 0)
    {
        return;
    }

    /*
     * The advertisement and the scan response hold 31 bytes each. A field that does not fit fails
     * the assert, which resets the chip (fatal.c).
     */

    // advertisement: flags 3 + short name 2 + 10 + service UUIDs 2 + 2 x 2 = 21 bytes
    memset(&f, 0, sizeof(f));
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.uuids16 = app_ble_adv_uuids;
    f.num_uuids16 = sizeof(app_ble_adv_uuids) / sizeof(app_ble_adv_uuids[0]);
    f.uuids16_is_complete = 1;
    f.name = (const uint8_t *)APP_BLE_SHORT_NAME;
    f.name_len = sizeof(APP_BLE_SHORT_NAME) - 1;
    f.name_is_complete = 0;

    rc = ble_gap_adv_set_fields(&f);
    assert(rc == 0);

    // scan response: complete name 2 + 12 = 14 bytes
    memset(&f, 0, sizeof(f));
    f.name = (const uint8_t *)name;
    f.name_len = (uint8_t)strlen(name);
    f.name_is_complete = 1;

    rc = ble_gap_adv_rsp_set_fields(&f);
    assert(rc == 0);

    memset(&p, 0, sizeof(p));
    p.conn_mode = BLE_GAP_CONN_MODE_UND;            // connectable, undirected
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;            // general discoverable
    p.itvl_min = BLE_GAP_ADV_ITVL_MS(APP_BLE_ADV_ITVL_MS);
    p.itvl_max = BLE_GAP_ADV_ITVL_MS(APP_BLE_ADV_ITVL_MS);

    rc = ble_gap_adv_start(app_ble_own_addr_type, NULL, BLE_HS_FOREVER, &p, app_ble_gap_event, NULL);
    assert(rc == 0);
}

// NimBLE is ready: called at start-up and after a host reset
static void app_ble_on_sync(void)
{
    int rc;

    // the GATT table is built; any later malloc() asserts (nimble_malloc.c)
    nimble_arena_seal();

    if (ch592_port_get_cfg()->public_addr != NULL)
    {
        app_ble_own_addr_type = BLE_OWN_ADDR_PUBLIC;
    }
    else
    {
        rc = ble_hs_id_set_rnd(app_ble_random_addr);
        assert(rc == 0);
        app_ble_own_addr_type = BLE_OWN_ADDR_RANDOM;
    }

    app_ble_adv_start();

    // measure now, before a central connects, and then every APP_SENSOR_PERIOD_MS
    (void)ble_npl_callout_reset(&app_ble_measure_co, 0);
}

// ---- public ----

int app_ble_init(void)
{
    int rc;

    ble_hs_cfg.sync_cb = app_ble_on_sync;

    /*
     * Legacy Just Works pairing with bonding (BLE_SM_* in syscfg.yml). The central gets the board's
     * LTK, to encrypt again after a reconnect. The board gets the central's IRK and identity
     * address: the controller resolves the central's changing addresses with it, and the bond is
     * stored under the identity.
     */
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ID;

    /*
     * Bond store full: the pairing of a new central is refused; a bonded central can still pair
     * again. The application makes room with ble_store_util_delete_peer() (one bond) or
     * ble_store_clear() (all). This example never does; a product needs a button or a command for
     * it. ble_store_df_status_drop_oldest drops the bond written longest ago instead.
     */
    ble_hs_cfg.store_status_cb = ble_store_df_status_refuse;

    // a flash error is counted in ble_store_df_get_stats(); the store keeps what it could read
    (void)ble_store_df_init();

    // the measurement timer, which starts in app_ble_on_sync()
    ble_npl_callout_init(&app_ble_measure_co, nimble_port_get_dflt_eventq(), app_ble_measure, NULL);

    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(app_ble_svcs);

    if (rc != 0)
    {
        return rc;
    }

    rc = ble_gatts_add_svcs(app_ble_svcs);

    if (rc != 0)
    {
        return rc;
    }

    return ota_init();              // the update request (ota.h)
}
