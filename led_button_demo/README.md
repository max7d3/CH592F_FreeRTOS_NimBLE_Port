# led_button_demo

The full sample: an LED you control from a phone and a button that notifies it.
It exercises everything the port offers (custom 128-bit service, read / write /
notify, Just Works pairing with bonds kept in DataFlash, a FreeRTOS task fed by
a queue, a GPIO interrupt that wakes the chip from Sleep) and is the image the
board tests run against.

## On air

Connectable advertising every 250 ms, short name `CH592_RTOS`; the scan
response has the complete name `CH592_NimBLE_RTOS` (`syscfg.yml`,
`BLE_SVC_GAP_DEVICE_NAME`).

Service `7e1b0010-c592-4f72-8a3b-6b1e5d0c4a00`, characteristics
`7e1b00xx-c592-4f72-8a3b-6b1e5d0c4a00`:

| xx   | Name       | Value                              | Access                      |
|------|------------|------------------------------------|-----------------------------|
| 0x11 | blink rate | 1 byte, Hz, 1..10                  | read, write (with response) |
| 0x12 | blink      | 1 byte, 1 = blinking, 0 = steady on | read, write (with response) |
| 0x13 | button     | 1 byte, 0 = pressed, 1 = released  | read, notify                |

Each has a User Description. Invalid writes are refused (0x13 out of range,
0x0D wrong length). Details: `src/app_ble.h`.

## Hardware

WeAct CH592F board: LED on PA8, BOOT button on PB22 (`inc/board.h`). The button
is an edge interrupt (it wakes the chip from Sleep), debounced by a 20 ms poll
that runs only until the level is stable (`src/button.c`).

## Build, flash, update

In the folder above (its README has the details):

    python3 tools/build.py led_button_demo
    python3 tools/flash.py led_button_demo      # the first time, with a WCH-LinkE
    python3 tools/dfu_upload.py led_button_demo/build/update.img --app CH592_NimBLE_RTOS      # later, over BLE

The update request: service `46d56f49-d566-4d52-9926-951a9415abca`, write `DF` to
`46d56f4a-d566-4d52-9926-951a9415abca` (`src/ota.h`).

## Try it

nRF Connect (Android): connect to `CH592_NimBLE_RTOS`, write `05` to the blink
rate, subscribe to the button and press BOOT (with a pen: a finger next to the
32 kHz crystal pins can stop it, and the chip then resets, see the top-level README).

## Board test

`tools/board_test.py` (Python 3, `bleak`, BlueZ on Linux) runs the whole sample
over the air: GATT table, values and errors, a 200-write burst, 10 connect
cycles, pairing, re-encryption with the bond, repeat pairing. `--button 60`
checks the button's notifications while someone presses it.

```
python3 tools/board_test.py             # 32/32 checks on this image
```

## Low power

The defaults: Sleep mode between radio events (`CH592_PORT_SLEEP 3` in
`inc/FreeRTOSConfig.h`), every pin pulled up at boot (`src/main.c`). A blinking
LED wakes the chip at every toggle and costs more than the radio: write blink
= 0 for the lowest current (the LED task then waits for a command).
`DCDC_ENABLE=1` in `project.toml` `defines` only on boards with the DC-DC
inductor. More in the top-level README.
