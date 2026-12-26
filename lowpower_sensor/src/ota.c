// ota.c: the request to start the DFU app (ota.h)

#include "ota.h"

#include "host/ble_hs.h"
#include "nimble/nimble_port.h"

#include "ble_store_df.h"
#include "wch_df.h"

#include "../../boot/image.h"

#define OTA_RESET_MS            300     // the response to the write goes out first
#define OTA_STORE_MS            50      // retry period while a bond is being written
#define OTA_STORE_TRIES         60      // 3 s at most: a broken DataFlash must not block an update

// 46d56fxx-d566-4d52-9926-951a9415abca, least significant byte first, as NimBLE expects it
#define OTA_UUID(x)             BLE_UUID128_INIT(0xca, 0xab, 0x15, 0x94, 0x1a, 0x95, 0x26, 0x99, 0x52, 0x4d, 0x66, 0xd5, (x), 0x6f, 0xd5, 0x46)

static const ble_uuid128_t ota_svc_uuid = OTA_UUID(0x49);
static const ble_uuid128_t ota_request_uuid = OTA_UUID(0x4a);

static struct ble_npl_callout s_reset_co;
static uint8_t s_tries;

static void ota_reset(struct ble_npl_event *ev)
{
    (void)ev;

    if (ble_store_df_get_stats()->pending != 0 && s_tries < OTA_STORE_TRIES)
    {
        s_tries++;
        (void)ble_npl_callout_reset(&s_reset_co, ble_npl_time_ms_to_ticks32(OTA_STORE_MS));
        return;
    }

    wch_df_chip_reset(IMG_KEEP_DFU);    // does not return; stage-0 starts the DFU app
}

void ota_enter_dfu(void)
{
    s_tries = 0;
    (void)ble_npl_callout_reset(&s_reset_co, ble_npl_time_ms_to_ticks32(OTA_RESET_MS));
}

static int ota_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t v;

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (OS_MBUF_PKTLEN(ctxt->om) != 1)
    {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    if (os_mbuf_copydata(ctxt->om, 0, 1, &v) != 0 || v != OTA_REQUEST)
    {
        return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
    }

    ota_enter_dfu();

    return 0;
}

static const struct ble_gatt_svc_def ota_svcs[] =
{
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &ota_svc_uuid.u,
        .characteristics = (const struct ble_gatt_chr_def[])
        {
            {
                .uuid = &ota_request_uuid.u,
                .access_cb = ota_access,
                .flags = BLE_GATT_CHR_F_WRITE,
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

int ota_init(void)
{
    int rc;

    ble_npl_callout_init(&s_reset_co, nimble_port_get_dflt_eventq(), ota_reset, NULL);

    rc = ble_gatts_count_cfg(ota_svcs);

    if (rc != 0)
    {
        return rc;
    }

    return ble_gatts_add_svcs(ota_svcs);
}
