#pragma once

/*
 * app_ble: the BLE application of the template.
 *
 * All GAP and GATT callbacks run on the NimBLE task (ch592_port.h). They must not block, because
 * the link layer runs on the same task: hand longer work to an own task, for example through a
 * queue.
 *
 * On air: connectable advertising (ADV_IND) every APP_BLE_ADV_ITVL_MS with the name
 * APP_BLE_SHORT_NAME. The scan response has the complete name (BLE_SVC_GAP_DEVICE_NAME in
 * syscfg.yml). One connection at a time; advertising starts again when it ends.
 *
 * Service, UUIDs 4be300xx-9a50-4f00-b4ec-c145188fa468 (use an own random base for a product):
 *   0x10  the service
 *   0x11  value   0..APP_BLE_VALUE_MAX bytes   read, write (with response), notify
 * The value has a User Description (0x2901). A write stores it and notifies every subscribed
 * central, the writer included (echo). A longer write is rejected with 0x0D, wrong length.
 *
 * Nothing requires encryption; for that, add BLE_GATT_CHR_F_READ_ENC / BLE_GATT_CHR_F_WRITE_ENC to
 * the flags in app_ble.c. A central may pair (Just Works, bonding). DataFlash holds
 * BLE_STORE_MAX_BONDS bonds (ble_store_df.h); with all of them in use, the pairing of a new central
 * is refused.
 */

#include <stdint.h>

#define APP_BLE_SHORT_NAME      "CH592_Min"     // in the advertisement
#define APP_BLE_VALUE_MAX       20              // bytes: a notification carries ATT MTU (23) - 3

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

/*
 * Stores a value and notifies the subscribed centrals. Returns 0, or -1 if len > APP_BLE_VALUE_MAX.
 * Call it only on the NimBLE task, for example from a callout on nimble_port_get_dflt_eventq().
 */
int app_ble_value_set(const uint8_t *data, uint16_t len);
