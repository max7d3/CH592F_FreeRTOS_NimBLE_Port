#pragma once

/*
 * The application slot: takes an image (../../boot/image.h) in order, erases and writes as it
 * arrives. The first page, with the header, is written last, after the CRC over the flash matched:
 * until then stage-0 finds no valid application and starts the DFU app.
 * Call these functions on the NimBLE task only.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../../boot/image.h"

typedef enum
{
    IMAGE_OK = 0,
    IMAGE_DONE,                 // the last byte arrived, the image is valid and in place
    IMAGE_ERR_FORMAT,           // not an image for this product; nothing is erased
    IMAGE_ERR_STATE,            // no upload running, or more bytes than announced
    IMAGE_ERR_FLASH,            // an erase or write failed
    IMAGE_ERR_CRC               // complete, but the CRC is wrong

}image_rc_t;

/*
 * Starts an upload of len bytes. data: its first n bytes, at least the 64 of the header. They are
 * only checked here: pass them to image_data() too.
 */
image_rc_t image_start(uint32_t len, const uint8_t *data, uint32_t n);
image_rc_t image_data(const uint8_t *data, uint32_t n);
uint32_t image_offset(void);    // the next byte wanted, during an upload and after its end

bool image_app_valid(void);     // stage-0's check, but code under 256 B is refused too
