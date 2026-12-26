#pragma once

/*
 * ota: starts the DFU app, which then takes an update over BLE (../../README.md). Writing
 * OTA_REQUEST to the characteristic resets the chip into it.
 *
 *   service         46d56f49-d566-4d52-9926-951a9415abca
 *   characteristic  46d56f4a-d566-4d52-9926-951a9415abca   write (with response), 1 byte: DF
 *
 * Any central in range can do this; the DFU app returns to the application after 3 minutes without
 * a connection. To accept only paired centrals, add BLE_GATT_CHR_F_WRITE_ENC in ota.c.
 *
 * Another project needs ota.[ch], boot/image.h, device/linker/Link.ld, device/hal/wch_df.[ch], and
 * NIMBLE_ARENA_SIZE and version of project.toml.
 */

#define OTA_REQUEST             0xDF

// Registers the service. Call it in app_ble_init(), last. Returns 0, or NimBLE's error.
int ota_init(void);

/*
 * The same request from the application (a button, an own command). Call it on the NimBLE task. The
 * reset follows after ~300 ms, or up to 3 s later if a bond is still being written.
 */
void ota_enter_dfu(void);
