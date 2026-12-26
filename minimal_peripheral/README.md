# minimal_peripheral

The smallest useful BLE peripheral for the CH592F (FreeRTOS + NimBLE). Port
details (clock, crystal, bonds, low power): see the top-level README.

What it does:
- Advertises (connectable, every 250 ms): short name `CH592_Min`, complete name
  `CH592_Minimal` in the scan response.
- Just Works pairing with bonding (bonds in DataFlash); advertising restarts
  after a disconnect.
- One service with one characteristic "value" (up to 20 bytes): read, write
  (with response), notify. A write is stored and echoed as a notification.

UUIDs (`4be300xx-9a50-4f00-b4ec-c145188fa468`):
- service `4be30010-9a50-4f00-b4ec-c145188fa468`
- value `4be30011-9a50-4f00-b4ec-c145188fa468`

## Build, flash, update

In the folder above (its README has the details):

    python3 tools/build.py minimal_peripheral
    python3 tools/flash.py minimal_peripheral      # the first time, with a WCH-LinkE
    python3 tools/dfu_upload.py minimal_peripheral/build/update.img --app CH592_Minimal      # later, over BLE

The update request: service `46d56f49-d566-4d52-9926-951a9415abca`, write `DF` to
`46d56f4a-d566-4d52-9926-951a9415abca` (`src/ota.h`).

## Try it (nRF Connect, Android)

Scan, connect to `CH592_Minimal`, open the unknown service, tap the value's
read arrow, subscribe (the triple-arrow icon), then write some bytes: the
notification comes back with the same bytes.

## Your code

- `src/app_ble.c`, `// YOUR CODE:` in `app_ble_value_access()`: a central wrote
  the value. Keep it short; it runs on the NimBLE task.
- `app_ble_value_set()`: update the value from the application and notify.
  Call it only on the NimBLE task (for example from a NimBLE callout).
- `app_ble_on_sync()`: NimBLE is ready.
- `src/main.c`: create your own FreeRTOS tasks before the scheduler starts.
- New UUIDs, names: `src/app_ble.[ch]`, `BLE_SVC_GAP_DEVICE_NAME` in
  `syscfg.yml`.

## Low power

- `CH592_PORT_SLEEP` in `inc/FreeRTOSConfig.h`: 3 (default) = tickless sleep
  between radio events.
- `DCDC_ENABLE` in `project.toml` `defines`: only on boards with the DC-DC
  inductor.
- `APP_WATCHDOG` (`src/watchdog.h`): off by default; set to 1 for the watchdog.
