/*
 * Stage-0: at flash address 0, at most 4 KB, never updated over the air.
 *
 *   software reset with IMG_KEEP_DFU                  -> the DFU app
 *   valid application (image.h: header, product, CRC) -> the application
 *   otherwise                                         -> the DFU app
 *
 * The image starts as after a reset: 6.4 MHz, interrupts off. Stage-0 uses only the first 2 KB of
 * RAM, which the application's .highcode overwrites, so the application's .noinit section survives.
 */

#include "image.h"
#include "../device/headers/CH592SFR.h"

// The word at 0x14 is WCH's marker, at the same address in every WCH image.
__asm__(
    ".pushsection .init, \"ax\", @progbits\n"
    ".option push\n.option norvc\n"
    ".global _start\n"
    "_start: j 1f\n"
    ".word 0, 0, 0, 0, 0xF5F9BDA9\n"
    "1: la sp, _stack_top\n"
    "li t0, 0x1f\ncsrw 0xbc0, t0\n"             // pipeline and branch prediction on
    "la a0, _ram_lma\nla a1, _ram_start\nla a2, _ram_end\n"
    "2: lw t0, 0(a0)\nsw t0, 0(a1)\naddi a0, a0, 4\naddi a1, a1, 4\nbltu a1, a2, 2b\n"
    "la t0, stage0\njr t0\n"
    ".option pop\n.popsection\n");

/*
 * len: a multiple of 4. 121 KB take 158 ms at 6.4 MHz; with byte reads and without the pipeline
 * they take 690 ms.
 */
static uint32_t crc32(const uint32_t *t, uint32_t c, const uint32_t *p, uint32_t len)
{
    for (; len != 0; len -= 4)
    {
        c ^= *p++;
        c = t[(uint8_t)c] ^ (c >> 8);
        c = t[(uint8_t)c] ^ (c >> 8);
        c = t[(uint8_t)c] ^ (c >> 8);
        c = t[(uint8_t)c] ^ (c >> 8);
    }

    return c;
}

static int app_valid(void)
{
    const img_hdr_t *h = (const img_hdr_t *)IMG_APP_ADDR;
    uint32_t t[256];
    uint32_t c;

    if (h->magic != IMG_MAGIC || h->product != IMG_PRODUCT || h->hdr_size != IMG_HDR_SIZE ||
        h->img_size == 0 || (h->img_size & 3) != 0 || h->img_size > IMG_DFU_ADDR - IMG_APP_ADDR - IMG_HDR_SIZE)
    {
        return 0;
    }

    for (uint32_t i = 0; i < 256; i++)
    {
        c = i;
        for (int b = 0; b < 8; b++)
        {
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
        t[i] = c;
    }

    c = crc32(t, 0xFFFFFFFFu, (const uint32_t *)h, IMG_HDR_SIZE - 4);
    c = crc32(t, c, (const uint32_t *)(h + 1), h->img_size);

    return ~c == h->crc;
}

void __attribute__((noreturn)) stage0(void)
{
    int dfu = (R8_RESET_STATUS & RB_RESET_FLAG) == RST_FLAG_SW && R8_GLOB_RESET_KEEP == IMG_KEEP_DFU;

    R8_GLOB_RESET_KEEP = 0;

    if (dfu == 0 && app_valid() != 0)
    {
        ((void (*)(void))(IMG_APP_ADDR + IMG_HDR_SIZE))();
    }

    // no DFU app: wait for the probe or the BOOT button
    if (*(const volatile uint32_t *)IMG_DFU_ADDR != 0xFFFFFFFFu)
    {
        ((void (*)(void))IMG_DFU_ADDR)();
    }

    for (;;)
    {
    }
}
