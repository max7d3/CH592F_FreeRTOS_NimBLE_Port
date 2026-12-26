// app_ble.c: GAP (advertising, connections, pairing) and the echo service (app_ble.h)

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

// 4be300xx-9a50-4f00-b4ec-c145188fa468, least significant byte first, as NimBLE expects it
#define APP_BLE_UUID(x)         BLE_UUID128_INIT(0x68, 0xa4, 0x8f, 0x18, 0x45, 0xc1, 0xec, 0xb4, 0x00, 0x4f, 0x50, 0x9a, (x), 0x00, 0xe3, 0x4b)

// Characteristic User Description (Bluetooth Assigned Numbers); NimBLE has no name for it
#define APP_BLE_USER_DESC_UUID16    0x2901

static const ble_uuid128_t app_ble_svc_uuid = APP_BLE_UUID(0x10);
static const ble_uuid128_t app_ble_value_uuid = APP_BLE_UUID(0x11);

/*
 * Random static address (the two top bits set), least significant byte first: C5:92:4E:52:54:01.
 * Used only if the chip has no factory MAC address (main.c). All such boards share it, so a product
 * without factory addresses needs a unique one per device.
 */
static const uint8_t app_ble_random_addr[6] = { 0x01, 0x54, 0x52, 0x4E, 0x92, 0xC5 };

static uint8_t app_ble_own_addr_type;

// The value and its length. Used only on the NimBLE task.
static uint8_t app_ble_value[APP_BLE_VALUE_MAX];
static uint16_t app_ble_value_len;

// The value handle, set by NimBLE in ble_gatts_start()
static uint16_t app_ble_value_handle;

static void app_ble_adv_start(void);

// ---- service: value ----

/*
 * ble_gatts_chr_updated() notifies a connected central that has subscribed. The notification is
 * sent shortly after, with the value that the access callback returns at that time. Without a free
 * buffer it is dropped, and the next change sends the current value. For a bonded central that has
 * subscribed, NimBLE also marks the change in the bond store and notifies it after the next
 * encrypted reconnect. This costs one DataFlash write at the first change after a reconnect and one
 * at the reconnect, not one per change.
 */
int app_ble_value_set(const uint8_t *data, uint16_t len)
{
    if (len > APP_BLE_VALUE_MAX)
    {
        return -1;
    }

    memcpy(app_ble_value, data, len);
    app_ble_value_len = len;

    // during a host reset the connections are going away; only the value is stored
    if (ble_hs_synced() != 0)
    {
        ble_gatts_chr_updated(app_ble_value_handle);
    }

    return 0;
}

// Reads and notifications return the value; a write stores and notifies it (echo)
static int app_ble_value_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t buf[APP_BLE_VALUE_MAX];
    uint16_t len;

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    switch (ctxt->op)
    {
        case BLE_GATT_ACCESS_OP_READ_CHR:
            return os_mbuf_append(ctxt->om, app_ble_value, app_ble_value_len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;

        case BLE_GATT_ACCESS_OP_WRITE_CHR:
            if (OS_MBUF_PKTLEN(ctxt->om) > APP_BLE_VALUE_MAX)
            {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }

            if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0)
            {
                return BLE_ATT_ERR_UNLIKELY;
            }

            // YOUR CODE: act on buf[0..len) here. Do not block: this is the NimBLE task.

            // the echo
            (void)app_ble_value_set(buf, len);
            return 0;

        default:
            return BLE_ATT_ERR_UNLIKELY;
    }
}

// ---- service: table ----

// User Description: arg is the text
static int app_ble_dsc_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    const char *text = arg;

    (void)conn_handle;
    (void)attr_handle;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_DSC)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    return os_mbuf_append(ctxt->om, text, strlen(text)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/*
 * const keeps the service and characteristic arrays in flash; descriptor arrays and
 * BLE_UUID16_DECLARE() items are in RAM. ble_gatts_start() builds NimBLE's own table from these and
 * from ota.c's in a fixed arena (nimble_malloc.c): 20 B per attribute, 8 B more per CCCD. This
 * table: 5 attributes, 1 CCCD. If the arena is too small, the board resets at every start: raise
 * NIMBLE_ARENA_SIZE in project.toml. A bond holds up to BLE_STORE_DF_CCCDS (4) subscriptions, GATT's
 * Service Changed included.
 */
static const struct ble_gatt_svc_def app_ble_svcs[] =
{
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &app_ble_svc_uuid.u,
        .characteristics = (const struct ble_gatt_chr_def[])
        {
            {
                // NimBLE adds the CCCD (0x2902) because of BLE_GATT_CHR_F_NOTIFY
                .uuid = &app_ble_value_uuid.u,
                .access_cb = app_ble_value_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &app_ble_value_handle,
                .descriptors = (struct ble_gatt_dsc_def[])
                {
                    {
                        .uuid = BLE_UUID16_DECLARE(APP_BLE_USER_DESC_UUID16),
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = app_ble_dsc_access,
                        .arg = (void *)"Value",
                    },
                    {
                        0,
                    },
                },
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

    // advertisement: flags 3 + short name 2 + 9 = 14 bytes
    memset(&f, 0, sizeof(f));
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.name = (const uint8_t *)APP_BLE_SHORT_NAME;
    f.name_len = sizeof(APP_BLE_SHORT_NAME) - 1;
    f.name_is_complete = 0;

    rc = ble_gap_adv_set_fields(&f);
    assert(rc == 0);

    // scan response: complete name 2 + 13 = 15 bytes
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

    // YOUR CODE: NimBLE is ready; runs again after a host reset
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
