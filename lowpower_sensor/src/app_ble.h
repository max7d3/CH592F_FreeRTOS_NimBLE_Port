#pragma once

/*
 * app_ble: the BLE application of the battery sensor.
 *
 * All GAP and GATT callbacks and the measurement timer run on the NimBLE task (ch592_port.h). They
 * must not block, because the link layer runs on the same task. A measurement takes tens of
 * microseconds.
 *
 * On air: connectable advertising (ADV_IND) every APP_BLE_ADV_ITVL_MS with the name
 * APP_BLE_SHORT_NAME. The scan response has the complete name (BLE_SVC_GAP_DEVICE_NAME in
 * syscfg.yml). One connection at a time; advertising starts again when it ends. The advertisement
 * also lists the services 0x180F and 0x181A.
 *
 * Services of the Bluetooth SIG, which phones show without custom UUIDs:
 *   0x180F Battery Service         0x2A19 Battery Level   uint8, 0..100 %       read, notify
 *   0x181A Environmental Sensing   0x2A6E Temperature     sint16, 0.01 degC     read, notify
 *   0x1805 Current Time Service    0x2A2B Current Time    10 bytes (app_ble.c)  read, write
 * A read returns the last measured value; a notification is sent when a value has changed. A
 * central sets the clock (soft_rtc.h), which reads as zeros until then.
 *
 * Subscriptions to Battery Level, Temperature, Current Time (never notified) and GATT's Service
 * Changed fill the BLE_STORE_DF_CCCDS (4) slots of a bond: raise it before adding another notifying
 * characteristic.
 *
 * Nothing requires encryption; for that, add BLE_GATT_CHR_F_READ_ENC / BLE_GATT_CHR_F_WRITE_ENC to
 * the flags in app_ble.c. A central may pair (Just Works, bonding). DataFlash holds
 * BLE_STORE_MAX_BONDS bonds (ble_store_df.h); with all of them in use, the pairing of a new central
 * is refused.
 */

#define APP_BLE_SHORT_NAME      "CH592_Sens"    // in the advertisement

/*
 * 1000 ms: 23 uA on average with a 4.4 uA Sleep floor (WeAct board, DC-DC on), ~13 months from a
 * CR2032. One advertising event takes ~17.5 uC. A shorter interval is found and connected faster.
 * Apple lists 152.5, 211.25 and 318.75 ms among the intervals that iOS discovers best.
 */
#define APP_BLE_ADV_ITVL_MS     1000

// Period of the temperature and battery measurement
#define APP_SENSOR_PERIOD_MS    60000

/*
 * Sets up the bond store, pairing and the GATT services. Call it after ch592_port_init() and before
 * ch592_port_start(). Returns 0, or NimBLE's error from registering the services.
 */
int app_ble_init(void);
