# lowpower_sensor

A battery sensor for the WCH CH592F (FreeRTOS + NimBLE) that phones understand
without custom UUIDs. It advertises as `CH592_Sens` (scan response:
`CH592_Sensor`), every 1000 ms, connectable, and offers three standard Bluetooth
SIG services:

| Service | Characteristic | Format | Properties |
|---|---|---|---|
| Battery 0x180F | Battery Level 0x2A19 | uint8, % (0..100) | read, notify |
| Environmental Sensing 0x181A | Temperature 0x2A6E | sint16, 0.01 degC, little endian | read, notify |
| Current Time 0x1805 | Current Time 0x2A2B | 10 bytes: year (LE), month, day, h, min, s, weekday, 1/256 s, reason | read, write |

Both come from the chip's own ADC (`src/sensor.c`, WCH's register sequences):
the die temperature and the supply voltage. They are measured right after
start-up and then every `APP_SENSOR_PERIOD_MS` (60000, `src/app_ble.h`). A read
returns the last measured value; a subscribed phone gets a notification when a
value changed. Just Works pairing and bonding are supported (not required).

The temperature is the die temperature (self-heating is negligible at this duty
cycle); the accuracy is a few degC.

## The clock

`device/hal/soft_rtc.c` keeps the time from the RTC's own counter: no timer and
no wake-up, it adds the 32 kHz cycles counted since the time was set when it
is read. A central writes the Current Time (normally the phone's local time);
until then a read gives all zeros. In the application:
`soft_rtc_get_ms()` (ms since 1970, 0 if not set) and `soft_rtc_to_tm()`
(the calendar). The time is lost at a reset or power cycle. Its accuracy is
the 32 kHz clock's (~8.5 s a day on the bench board's crystal, which runs
~-98 ppm): `soft_rtc_set_trim_ppm()` corrects a measured error, or let the
phone set the time at every connection. Anyone in range can write it (no
pairing needed): add `BLE_GATT_CHR_F_WRITE_ENC` in `src/app_ble.c` to require
an encrypted link.

## Battery percentage

Linear between `SENSOR_BATT_EMPTY_MV` (2000 mV = 0 %) and `SENSOR_BATT_FULL_MV`
(3000 mV = 100 %) in `src/sensor.c`: a CR2032 or 2 x AA. On a board that powers
the chip through an LDO from USB the chip sees the LDO's output, so the value
stays 100 %.

## Build, flash, update

In the folder above (its README has the details):

    python3 tools/build.py lowpower_sensor
    python3 tools/flash.py lowpower_sensor      # the first time, with a WCH-LinkE
    python3 tools/dfu_upload.py lowpower_sensor/build/update.img --app CH592_Sensor      # later, over BLE

The update request: service `46d56f49-d566-4d52-9926-951a9415abca`, write `DF` to
`46d56f4a-d566-4d52-9926-951a9415abca` (`src/ota.h`).

## See the values (Android, nRF Connect)

Scan, connect to `CH592_Sens` (or `CH592_Sensor`). Under "Battery Service" and
"Environmental Sensing" use read or the notify button. Temperature is shown as
a value in 0.01 degC (nRF Connect decodes 0x2A6E as degrees). The time: under
"Current Time Service" write the 10 bytes by hand (e.g. `EA070B07150000060001`
= 2026-11-07 21:00:00, a Saturday) and read it back.

## Current

Measured on the WeAct board with a Nordic PPK2 (2026-12-11, `DCDC_ENABLE=1`,
advertising every 1 s, the WCH-LinkE disconnected, the board's LDO included:
its datasheet gives 2-3 uA of its own): **average 23 uA**, the Sleep floor
4.4 uA, one advertising event ~3.5 ms at ~5 mA (~17.5 uC), peak 11 mA. A
CR2032 (~225 mAh) lasts about 13 months. Faster advertising connects faster
and costs more current.

## Low-power knobs

- `CH592_PORT_SLEEP` in `inc/FreeRTOSConfig.h` (default 3, the deepest
  sleep).
- `DCDC_ENABLE` in `project.toml` `defines`, only on boards with the DC-DC
  inductor: it lowered the radio peak from 18 to 14 mA and the average by ~30 %.
- Every pin is pulled up at boot (`src/main.c`): a floating input costs
  current in Sleep. A pin that must float or be driven is set after that.
- `APP_WATCHDOG` (`src/watchdog.h`): optional hang watchdog, off by default.

For the port details (clock, crystal, bonds, memory, random numbers) see the
top-level README of the repository.
