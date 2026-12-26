/*
 * smp.c: the BLE side of the DFU app: SMP (mcumgr) over GATT, as much as nRF Connect Device Manager
 * needs for an update.
 *
 *   group 0 (OS)     5 reset, 8 bootloader info ("MCUboot"; mode 7 = Firmware Loader: upload into
 *                    the one slot, no test or confirm)
 *   group 1 (image)  0 image list (empty, because the phone skips an image with a listed hash),
 *                    1 upload
 *
 * Any other command gets rc 8 (not supported), and the phone uses its defaults. One request per GATT
 * write; the answer is a notification. No pairing: anyone in range can update the board.
 */

#include "smp.h"

#include <assert.h>
#include <string.h>

#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "nimble/nimble_port.h"

#include "ch592_port.h"
#include "nimble_malloc.h"
#include "wch_df.h"

#include "image.h"

#define ADV_ITVL_MS     100
#define ALONE_MS        180000u     // not connected for this long: back to the application
#define RESET_MS        300u        // delay of the reset command, so that its answer goes out first

#define SMP_HDR         8
#define SMP_MAX         (BLE_ATT_MTU_DFLT > 247 ? BLE_ATT_MTU_DFLT : 247)

enum { GRP_OS = 0, GRP_IMAGE = 1, OS_RESET = 5, OS_BOOTLOADER = 8, IMG_STATE = 0, IMG_UPLOAD = 1 };
enum { OP_READ = 0, OP_WRITE = 2 };
enum { RC_OK = 0, RC_UNKNOWN = 1, RC_INVAL = 3, RC_BAD_STATE = 6, RC_NOTSUP = 8 };

// 8d53dc1d-1db7-4cd3-868b-8a527460aa84, da2e7828-fbce-4e01-ae9e-261174997c48
static const ble_uuid128_t s_svc_uuid = BLE_UUID128_INIT(0x84, 0xaa, 0x60, 0x74, 0x52, 0x8a, 0x8b, 0x86,
                                                         0xd3, 0x4c, 0xb7, 0x1d, 0x1d, 0xdc, 0x53, 0x8d);
static const ble_uuid128_t s_chr_uuid = BLE_UUID128_INIT(0x48, 0x7c, 0x99, 0x74, 0x11, 0x26, 0x9e, 0xae,
                                                         0x01, 0x4e, 0xce, 0xfb, 0x28, 0x78, 0x2e, 0xda);

// Static random address for a chip without a factory address (main.c), the same on every board.
static const uint8_t s_random_addr[6] = { 0x02, 0x54, 0x52, 0x4E, 0x92, 0xC5 };

static uint16_t s_chr;
static uint8_t s_req[SMP_MAX];
static uint8_t s_rsp[64];
static bool s_done;                     // a new application is in place: reset on disconnect
static image_rc_t s_result;             // how the last upload ended; IMAGE_OK while it runs
static struct ble_npl_callout s_alone_co;
static struct ble_npl_callout s_reset_co;

static void adv_start(void);

// ---- CBOR, the subset that SMP uses ----

typedef struct
{
    const uint8_t *p;
    const uint8_t *end;
    bool ok;

}cbor_t;

// The head of an item: returns its type (0..7); num: its value, or the length of a string or map.
static uint8_t cbor_head(cbor_t *c, uint32_t *num)
{
    uint8_t b = c->p < c->end ? *c->p++ : 0xFF;
    uint32_t n = b & 31u;

    if (n >= 24 && n <= 26)
    {
        uint32_t size = 1u << (n - 24);

        n = 0;
        while (size-- != 0 && c->p < c->end)
        {
            n = (n << 8) | *c->p++;
        }
    }
    else if (n > 26)
    {
        c->ok = false;                  // 64-bit, or of unknown length: not supported
    }

    *num = n;
    return b >> 5;
}

// The content of a byte or text string
static const uint8_t *cbor_str(cbor_t *c, uint32_t len)
{
    const uint8_t *s = c->p;

    if (c->ok == false || len > (uint32_t)(c->end - c->p))
    {
        c->ok = false;
        return s;
    }

    c->p += len;
    return s;
}

static uint8_t *cbor_put(uint8_t *p, uint8_t type, uint32_t n)
{
    type <<= 5;

    if (n < 24)
    {
        *p++ = type | (uint8_t)n;
        return p;
    }

    *p++ = type | 26;
    *p++ = (uint8_t)(n >> 24);
    *p++ = (uint8_t)(n >> 16);
    *p++ = (uint8_t)(n >> 8);
    *p++ = (uint8_t)n;
    return p;
}

static uint8_t *cbor_text(uint8_t *p, const char *s)
{
    uint32_t n = strlen(s);

    p = cbor_put(p, 3, n);
    memcpy(p, s, n);
    return p + n;
}

static uint8_t *cbor_uint(uint8_t *p, const char *key, uint32_t n)
{
    return cbor_put(cbor_text(p, key), 0, n);
}

// The arguments of a request. Other keys are skipped.
typedef struct
{
    uint32_t off, len, n, image;
    const uint8_t *data;
    bool has_off, has_len;
    bool mode;                          // "query" is "mode"

}args_t;

static bool parse(const uint8_t *p, uint32_t len, args_t *a)
{
    cbor_t c = { .p = p, .end = p + len, .ok = true };
    uint32_t pairs, n;
    bool open;                          // a map without a length, ends with 0xFF

    memset(a, 0, sizeof(*a));

    if (len == 0)
    {
        return true;
    }

    open = *p == 0xBF;

    if (open == true)
    {
        c.p++;
        pairs = 0xFFFF;
    }
    else if (cbor_head(&c, &pairs) != 5)
    {
        return false;
    }

    while (pairs-- != 0 && c.ok == true)
    {
        const uint8_t *key, *s = NULL;
        uint32_t klen;
        uint8_t type;

        if (open == true && c.p < c.end && *c.p == 0xFF)
        {
            break;
        }

        if (cbor_head(&c, &klen) != 3)
        {
            return false;
        }
        key = cbor_str(&c, klen);
        type = cbor_head(&c, &n);

        if (type == 2 || type == 3)
        {
            s = cbor_str(&c, n);
        }
        else if (type != 0 && type != 7)
        {
            return false;
        }

#define KEY(k)  (c.ok == true && klen == sizeof(k) - 1 && memcmp(key, k, sizeof(k) - 1) == 0)
        if (KEY("off") && type == 0)
        {
            a->off = n;
            a->has_off = true;
        }
        else if (KEY("len") && type == 0)
        {
            a->len = n;
            a->has_len = true;
        }
        else if (KEY("image") && type == 0)
        {
            a->image = n;
        }
        else if (KEY("data") && type == 2)
        {
            a->data = s;
            a->n = n;
        }
        else if (KEY("query") && type == 3)
        {
            a->mode = n == 4 && memcmp(s, "mode", 4) == 0;
        }
#undef KEY
    }

    return c.ok;
}

// ---- commands: write the answer to p, return its end ----

static uint8_t *error(uint8_t *p, uint32_t rc)
{
    return cbor_uint(cbor_put(p, 5, 1), "rc", rc);
}

static uint8_t *cmd_upload(uint16_t conn, const args_t *a, uint8_t *p)
{
    image_rc_t rc = IMAGE_OK;

    if (a->has_off == false || a->data == NULL || a->image != 0)
    {
        return error(p, RC_INVAL);
    }

    if (a->off == 0)
    {
        // 7.5-15 ms interval for the upload; the central may refuse it
        struct ble_gap_upd_params fast = { .itvl_min = 6, .itvl_max = 12, .latency = 0, .supervision_timeout = 500 };

        s_done = false;
        s_result = IMAGE_OK;
        rc = a->has_len == true ? image_start(a->len, a->data, a->n) : IMAGE_ERR_FORMAT;
        (void)ble_gap_update_params(conn, &fast);
    }

    /*
     * An unexpected offset: during an upload a request got lost, and the answer has the expected
     * offset. After the last chunk its answer got lost, and s_result is sent again.
     */
    if (rc == IMAGE_OK && a->off == image_offset())
    {
        rc = image_data(a->data, a->n);
    }
    else if (rc == IMAGE_OK)
    {
        rc = s_result;
    }

    switch (rc)
    {
        case IMAGE_OK:
            return cbor_uint(cbor_uint(cbor_put(p, 5, 2), "rc", RC_OK), "off", image_offset());

        case IMAGE_DONE:
        case IMAGE_ERR_CRC:
            s_result = rc;
            s_done = rc == IMAGE_DONE;
            p = cbor_uint(cbor_uint(cbor_put(p, 5, 3), "rc", RC_OK), "off", image_offset());
            p = cbor_text(p, "match");
            *p++ = s_done == true ? 0xF5 : 0xF4;
            return p;

        case IMAGE_ERR_FORMAT:
            return error(p, RC_INVAL);

        case IMAGE_ERR_STATE:
            return error(p, RC_BAD_STATE);

        default:
            s_result = rc;
            return error(p, RC_UNKNOWN);
    }
}

static uint8_t *command(uint16_t conn, uint8_t op, uint16_t group, uint8_t id, const args_t *a, uint8_t *p)
{
    if (group == GRP_IMAGE && id == IMG_UPLOAD && op == OP_WRITE)
    {
        return cmd_upload(conn, a, p);
    }

    if (group == GRP_IMAGE && id == IMG_STATE && op == OP_READ)
    {
        p = cbor_put(cbor_text(cbor_put(p, 5, 2), "images"), 4, 0);
        return cbor_uint(p, "splitStatus", 0);
    }

    if (group == GRP_OS && id == OS_BOOTLOADER && op == OP_READ)
    {
        p = cbor_put(p, 5, 1);
        return a->mode == true ? cbor_uint(p, "mode", 7) : cbor_text(cbor_text(p, "bootloader"), "MCUboot");
    }

    if (group == GRP_OS && id == OS_RESET && op == OP_WRITE)
    {
        (void)ble_npl_callout_reset(&s_reset_co, ble_npl_time_ms_to_ticks32(RESET_MS));
        return error(p, RC_OK);
    }

    return error(p, RC_NOTSUP);
}

/*
 * A request: the SMP header, then a CBOR map. The header: op (bits 0-2) and version (bits 3-4),
 * flags, length (2 bytes, big endian), group (2 bytes, big endian), sequence number, command.
 */
static int smp_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    struct os_mbuf *om;
    uint8_t *end;
    uint16_t len;
    args_t a;

    (void)attr;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ble_hs_mbuf_to_flat(ctxt->om, s_req, sizeof(s_req), &len) != 0 || len < SMP_HDR ||
        len != SMP_HDR + ((s_req[2] << 8) | s_req[3]))
    {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    memcpy(s_rsp, s_req, SMP_HDR);
    s_rsp[0] = s_req[0] + 1u;           // the op of the response

    if (parse(s_req + SMP_HDR, len - SMP_HDR, &a) == true)
    {
        end = command(conn, s_req[0] & 7u, (uint16_t)((s_req[4] << 8) | s_req[5]), s_req[7], &a, s_rsp + SMP_HDR);
    }
    else
    {
        end = error(s_rsp + SMP_HDR, RC_INVAL);
    }

    len = (uint16_t)(end - s_rsp);
    s_rsp[2] = 0;
    s_rsp[3] = (uint8_t)(len - SMP_HDR);

    // without a buffer the answer is lost, and the central asks again after its timeout
    om = ble_hs_mbuf_from_flat(s_rsp, len);
    if (om != NULL)
    {
        (void)ble_gatts_notify_custom(conn, s_chr, om);
    }

    return 0;
}

static const struct ble_gatt_svc_def s_svcs[] =
{
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (const struct ble_gatt_chr_def[])
        {
            {
                .uuid = &s_chr_uuid.u,
                .access_cb = smp_access,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_chr,
            },
            { 0 },
        },
    },
    { 0 },
};

// ---- reset ----

static void reset_now(struct ble_npl_event *ev)
{
    (void)ev;

    wch_df_chip_reset(0);               // stage-0 starts the application if it is valid, else the DFU app
}

static void alone(struct ble_npl_event *ev)
{
    if (image_app_valid() == true)
    {
        reset_now(ev);
    }

    // no valid application (an interrupted update): keep advertising, but sleep between the events
    ch592_port_sleep_hold(false);
}

// ---- GAP ----

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status != 0)
            {
                adv_start();
                break;
            }
            ble_npl_callout_stop(&s_alone_co);
            ch592_port_sleep_hold(true);
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            if (s_done == true)
            {
                reset_now(NULL);
            }
            adv_start();
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            if (event->adv_complete.reason == BLE_HS_EPREEMPTED)
            {
                adv_start();
            }
            break;

        default:
            break;
    }

    return 0;
}

static void adv_start(void)
{
    struct ble_hs_adv_fields f;
    struct ble_gap_adv_params p;
    const char *name = ble_svc_gap_device_name();
    int rc;

    if (ble_hs_synced() == 0 || ble_gap_adv_active() != 0)
    {
        return;
    }

    memset(&f, 0, sizeof(f));
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.uuids128 = &s_svc_uuid;
    f.num_uuids128 = 1;
    f.uuids128_is_complete = 1;
    rc = ble_gap_adv_set_fields(&f);
    assert(rc == 0);

    memset(&f, 0, sizeof(f));
    f.name = (const uint8_t *)name;
    f.name_len = (uint8_t)strlen(name);
    f.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&f);
    assert(rc == 0);

    memset(&p, 0, sizeof(p));
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    p.itvl_min = BLE_GAP_ADV_ITVL_MS(ADV_ITVL_MS);
    p.itvl_max = BLE_GAP_ADV_ITVL_MS(ADV_ITVL_MS);
    rc = ble_gap_adv_start(ch592_port_get_cfg()->public_addr != NULL ? BLE_OWN_ADDR_PUBLIC : BLE_OWN_ADDR_RANDOM,
                           NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    assert(rc == 0);

    (void)ble_npl_callout_reset(&s_alone_co, ble_npl_time_ms_to_ticks32(ALONE_MS));
}

static void on_sync(void)
{
    nimble_arena_seal();

    if (ch592_port_get_cfg()->public_addr == NULL)
    {
        int rc = ble_hs_id_set_rnd(s_random_addr);
        assert(rc == 0);
    }

    adv_start();
}

int smp_init(void)
{
    int rc;

    ble_hs_cfg.sync_cb = on_sync;
    ble_npl_callout_init(&s_alone_co, nimble_port_get_dflt_eventq(), alone, NULL);
    ble_npl_callout_init(&s_reset_co, nimble_port_get_dflt_eventq(), reset_now, NULL);
    ch592_port_sleep_hold(true);

    ble_svc_gap_init();
    ble_svc_gatt_init();
    rc = ble_gatts_count_cfg(s_svcs);

    return rc != 0 ? rc : ble_gatts_add_svcs(s_svcs);
}
