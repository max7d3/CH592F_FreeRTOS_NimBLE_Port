#pragma once

/*
 * The application image, as tools/build.py writes it and stage-0 and the DFU app read it. It
 * is an MCUboot image, because nRF Connect Device Manager accepts nothing else.
 *
 *   0x00  MCUboot's header (32 B), hdr_size = 64
 *   0x20  the product word, 24 B reserved, the CRC
 *   0x40  the code, linked to IMG_APP_ADDR + 64 (Link.ld)
 *   end   MCUboot's trailer with a SHA-256, for the phone app; not checked on the board
 *
 * CRC: zlib's CRC-32 over the header before it, then the code.
 * build.py parses the IMG_ values from this file: keep them plain literals with the suffix u.
 */

#include <stdint.h>

#define IMG_APP_ADDR            0x01000u    // the application slot, up to IMG_DFU_ADDR
#define IMG_DFU_ADDR            0x50000u    // the DFU app: no header, starts at its first byte
#define IMG_MAGIC               0x96F3B83Du // MCUboot's
#define IMG_HDR_SIZE            64u

/*
 * The product word: an image with another one is refused. Give each kind of device its own. Set it
 * before the first flash, because stage-0 and the DFU app have it built in and cannot be updated
 * over the air.
 */
#define IMG_PRODUCT             0x32393543u // "C592"

// In R8_GLOB_RESET_KEEP: start the DFU app. The register survives every reset but a power-on.
#define IMG_KEEP_DFU            0xDFu

typedef struct
{
    uint32_t magic;
    uint32_t load_addr;         // 0
    uint16_t hdr_size;
    uint16_t protect_tlv_size;  // 0
    uint32_t img_size;          // the code alone, in bytes, a multiple of 4
    uint32_t flags;             // 0
    uint8_t ver_major;
    uint8_t ver_minor;
    uint16_t ver_revision;
    uint32_t ver_build;
    uint32_t pad1;
    uint32_t product;           // IMG_PRODUCT
    uint32_t reserved[6];
    uint32_t crc;

}img_hdr_t;

_Static_assert(sizeof(img_hdr_t) == IMG_HDR_SIZE, "img_hdr_t");
