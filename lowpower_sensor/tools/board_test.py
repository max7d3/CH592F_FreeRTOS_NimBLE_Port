#!/usr/bin/env python3
"""Board test of lowpower_sensor, from a Linux PC (BlueZ, bleak).

    python3 tools/board_test.py [--wait 130]

The board (CH592_Sensor) must be advertising, with no other central connected.
Checks:
  - Battery Level (0x2A19, 0..100 %) and Temperature (0x2A6E, sint16 0.01 degC,
    5..60 degC): read and subscribe
  - Current Time (0x2A2B): set to the PC's local time; read back at once and
    after 10 s, both within 1 s
  - --wait SECONDS: the link holds that long; the notifications are listed (the
    board measures every 60 s and notifies a value only when it changed)
  - 3 cycles of connect / read / disconnect
  - Just Works pairing, then a reconnect with the bond
BlueZ forgets the board at the start and at the end.
"""
import argparse
import asyncio
import datetime as dt
import struct
import subprocess
import sys

from bleak import BleakClient, BleakScanner

NAME = 'CH592_Sensor'
BAT = '00002a19-0000-1000-8000-00805f9b34fb'
TEMP = '00002a6e-0000-1000-8000-00805f9b34fb'
TIME = '00002a2b-0000-1000-8000-00805f9b34fb'

checks = []


def check(ok, text):
    checks.append(ok)
    print(f'{"ok  " if ok else "FAIL"} {text}')


async def find():
    dev = await BleakScanner.find_device_by_name(NAME, timeout=30)
    if dev is None:
        raise RuntimeError(f'{NAME} not found')
    return dev


async def values(c):
    bat = bytes(await c.read_gatt_char(BAT))
    temp = bytes(await c.read_gatt_char(TEMP))
    return bat, temp


def cts_pack(t):
    return struct.pack('<HBBBBBBBB', t.year, t.month, t.day, t.hour, t.minute, t.second,
                       t.isoweekday(), t.microsecond * 256 // 1000000, 1)


def cts_unpack(b):
    y, mo, d, h, mi, s, wd, frac, _ = struct.unpack('<HBBBBBBBB', b)
    return dt.datetime(y, mo, d, h, mi, s, frac * 1000000 // 256), wd


async def time_checks(c):
    await c.write_gatt_char(TIME, cts_pack(dt.datetime.now()), response=True)
    for wait in (0, 10):
        await asyncio.sleep(wait)
        t, wd = cts_unpack(bytes(await c.read_gatt_char(TIME)))
        err = (t - dt.datetime.now()).total_seconds()
        check(abs(err) < 1 and wd == t.isoweekday(), f'current time after {wait} s: {t:%Y-%m-%d %H:%M:%S.%f}'[:-3]
              + f', {err:+.2f} s against the PC')


async def run(args):
    dev = await find()
    subprocess.run(['bluetoothctl', 'remove', dev.address], capture_output=True)
    dev = await find()
    async with BleakClient(dev, timeout=20) as c:
        bat, temp = await values(c)
        check(len(bat) == 1 and bat[0] <= 100, f'battery level {list(bat)} %')
        t = struct.unpack('<h', temp)[0] / 100 if len(temp) == 2 else None
        check(t is not None and 5 <= t <= 60, f'temperature {t} degC')
        got = []
        await c.start_notify(BAT, lambda _s, d: got.append(('battery', bytes(d))))
        await c.start_notify(TEMP, lambda _s, d: got.append(('temp', struct.unpack('<h', bytes(d))[0] / 100)))
        check(True, 'subscribed to both')
        await time_checks(c)
        if args.wait:
            print(f'  waiting {args.wait:.0f} s for notifications ...')
            await asyncio.sleep(args.wait)
            print(f'  notifications: {got}')
            check(c.is_connected, f'link held for {args.wait:.0f} s')

    ok = 0
    for _ in range(3):
        try:
            async with BleakClient(await find(), timeout=20) as c:
                bat, temp = await values(c)
                ok += len(bat) == 1 and len(temp) == 2
        except Exception as e:      # noqa: BLE001
            print(f'  cycle: {e!r}')
    check(ok == 3, f'{ok}/3 connect / read / disconnect')

    async with BleakClient(await find(), timeout=20) as c:
        await c.pair()
        check(c.is_connected, 'Just Works pairing')
    await asyncio.sleep(2)
    async with BleakClient(await find(), timeout=20) as c:
        await asyncio.sleep(2)
        info = subprocess.run(['bluetoothctl', 'info', c.address], capture_output=True, text=True).stdout
        bat, temp = await values(c)
        check('Paired: yes' in info and len(temp) == 2, 'reconnect with the bond, read')
    subprocess.run(['bluetoothctl', 'remove', dev.address], capture_output=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--wait', type=float, default=0)
    args = ap.parse_args()
    try:
        asyncio.run(run(args))
    except Exception as e:          # noqa: BLE001
        check(False, f'aborted: {e!r}')
    print(f'{sum(checks)}/{len(checks)} checks passed')
    return 0 if all(checks) else 1


if __name__ == '__main__':
    sys.exit(main())
