#pragma once

/*
 * app_ble: the BLE application of the LED / button demo.
 *
 * All GAP and GATT callbacks and the button's poll timer run on the NimBLE task (ch592_port.h).
 * They must not block, because the link layer runs on the same task. LED commands go to the LED
 * task through its queue (led.h).
 *
 * On air: connectable advertising (ADV_IND) every APP_BLE_ADV_ITVL_MS with the name
 * APP_BLE_SHORT_NAME. The scan response has the complete name (BLE_SVC_GAP_DEVICE_NAME in
 * syscfg.yml). One connection at a time; advertising starts again when it ends.
 *
 * Service, UUIDs 7e1b00xx-c592-4f72-8a3b-6b1e5d0c4a00 (use an own random base for a product):
 *   0x10  the service
 *   0x11  blink rate   1 byte, 1..10 Hz                       read, write (with response)
 *   0x12  blink        1 byte, 1 = blinking, 0 = steady on    read, write (with response)
 *   0x13  button       1 byte, 0 = pressed, 1 = released      read, notify
 * Each has a User Description (0x2901). A rejected write changes nothing: 0x0D wrong length, 0x13
 * out of range, 0x11 the LED task's queue is full.
 *
 * Nothing requires encryption; for that, add BLE_GATT_CHR_F_READ_ENC / BLE_GATT_CHR_F_WRITE_ENC to
 * the flags in app_ble.c. A central may pair (Just Works, bonding). DataFlash holds
 * BLE_STORE_MAX_BONDS bonds (ble_store_df.h); with all of them in use, the pairing of a new central
 * is refused.
 */

#define APP_BLE_SHORT_NAME      "CH592_RTOS"    // in the advertisement

/*
 * One advertising event takes ~17.5 uC (DC-DC on), which is ~70 uA on average at 250 ms. A shorter
 * interval is found and connected faster. Apple lists 152.5, 211.25 and 318.75 ms among the
 * intervals that iOS discovers best.
 */
#define APP_BLE_ADV_ITVL_MS     250

/*
 * Sets up the bond store, pairing and the GATT services. Call it after ch592_port_init() and before
 * ch592_port_start(). Returns 0, or NimBLE's error from registering the services.
 */
int app_ble_init(void);
