// image.c: the application slot. See image.h.

#include "image.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "system_ch592.h"
#include "wch_df.h"

#include "nimble/nimble_npl.h"
#include "controller/ble_ll.h"
#include "ble_phy_ch592.h"

#define PAGE            WCH_DF_PAGE_SIZE
#define SLOT_SIZE       (IMG_DFU_ADDR - IMG_APP_ADDR)
#define WAIT_MS         30      // wait this long for an idle radio, then write anyway (a lost event is repeated)

static uint32_t s_page[PAGE / 4];       // the page being filled
static uint32_t s_first[PAGE / 4];      // the first page, with the header: written last
static uint32_t s_len;                  // 0: no upload running
static uint32_t s_off;

// zlib's CRC-32 by nibbles. In RAM, because code in flash is ~7x slower. len: a multiple of 4.
__HIGH_CODE __attribute__((noinline)) static uint32_t crc32(uint32_t c, const uint32_t *p, uint32_t len)
{
    static uint32_t t[16];

    if (t[1] == 0)
    {
        for (uint32_t i = 0; i < 16; i++)
        {
            uint32_t v = i;

            for (int b = 0; b < 4; b++)
            {
                v = (v >> 1) ^ (0xEDB88320u & (0u - (v & 1u)));
            }
            t[i] = v;
        }
    }

    for (; len != 0; len -= 4)
    {
        c ^= *p++;
        for (int i = 0; i < 8; i++)
        {
            c = t[c & 15u] ^ (c >> 4);
        }
    }

    return c;
}

static bool header_ok(const img_hdr_t *h)
{
    return h->magic == IMG_MAGIC && h->product == IMG_PRODUCT && h->hdr_size == IMG_HDR_SIZE &&
           (h->img_size & 3u) == 0 && h->img_size >= PAGE && h->img_size <= SLOT_SIZE - IMG_HDR_SIZE;
}

// Checks the image in the slot. first: its first page, in RAM or in the slot itself.
static bool slot_ok(const uint32_t *first)
{
    const img_hdr_t *h = (const img_hdr_t *)first;
    uint32_t c = 0xFFFFFFFFu;

    if (header_ok(h) == false)
    {
        return false;
    }

    c = crc32(c, first, IMG_HDR_SIZE - 4);
    c = crc32(c, (const uint32_t *)(h + 1), PAGE - IMG_HDR_SIZE);
    c = crc32(c, (const uint32_t *)(IMG_APP_ADDR + PAGE), h->img_size - (PAGE - IMG_HDR_SIZE));

    return ~c == h->crc;
}

bool image_app_valid(void)
{
    return slot_ok((const uint32_t *)IMG_APP_ADDR);
}

// Waits until the radio is idle, for WAIT_MS at most. The link layer's events run meanwhile.
static void wait_radio(void)
{
    TickType_t start = xTaskGetTickCount();

    while ((ble_phy_ch592_busy() != 0 || ble_npl_eventq_is_empty(&g_ble_ll_data.ll_evq) == false) &&
           xTaskGetTickCount() - start < pdMS_TO_TICKS(WAIT_MS))
    {
        ble_npl_ch592_wait(1);
    }
}

static bool program(uint32_t addr, const uint32_t *page)
{
    wait_radio();

    return wch_cf_write_page(addr, page) == WCH_DF_OK && memcmp((const void *)addr, page, PAGE) == 0;
}

// Stores the page that ends before s_off; erases first if it is a sector's first page.
static bool flush(void)
{
    uint32_t base = (s_off - 1u) & ~(PAGE - 1u);

    if (base % WCH_CF_SECTOR == 0)
    {
        wait_radio();
        if (wch_cf_erase(IMG_APP_ADDR + base) != WCH_DF_OK)
        {
            return false;
        }
    }

    if (base == 0)
    {
        memcpy(s_first, s_page, PAGE);
        return true;
    }

    return program(IMG_APP_ADDR + base, s_page);
}

image_rc_t image_start(uint32_t len, const uint8_t *data, uint32_t n)
{
    img_hdr_t h;

    s_len = 0;

    if (n < sizeof(h))
    {
        return IMAGE_ERR_FORMAT;
    }

    memcpy(&h, data, sizeof(h));

    // len includes MCUboot's trailer behind the code: stored, but not read
    if (header_ok(&h) == false || len > SLOT_SIZE || len < IMG_HDR_SIZE + h.img_size)
    {
        return IMAGE_ERR_FORMAT;
    }

    s_len = len;
    s_off = 0;

    return IMAGE_OK;
}

image_rc_t image_data(const uint8_t *data, uint32_t n)
{
    if (s_len == 0 || n > s_len - s_off)
    {
        return IMAGE_ERR_STATE;
    }

    while (n-- != 0)
    {
        uint32_t at = s_off % PAGE;

        if (at == 0)
        {
            memset(s_page, 0xFF, PAGE);
        }

        ((uint8_t *)s_page)[at] = *data++;
        s_off++;

        if ((s_off % PAGE == 0 || s_off == s_len) && flush() == false)
        {
            s_len = 0;
            return IMAGE_ERR_FLASH;
        }
    }

    if (s_off < s_len)
    {
        return IMAGE_OK;
    }

    s_len = 0;

    if (slot_ok(s_first) == false)
    {
        return IMAGE_ERR_CRC;
    }

    return program(IMG_APP_ADDR, s_first) == true ? IMAGE_DONE : IMAGE_ERR_FLASH;
}

uint32_t image_offset(void)
{
    return s_off;
}
