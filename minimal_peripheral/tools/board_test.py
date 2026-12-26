#!/usr/bin/env python3
"""Board test of minimal_peripheral, from a Linux PC (BlueZ, bleak).

    python3 tools/board_test.py

The board (CH592_Minimal) must be advertising, with no other central connected.
Checks:
  - the service and the value: read / write / notify, User Description
  - a write is stored, read back and notified
  - 21 bytes are refused
  - 5 cycles of connect / read / disconnect
  - Just Works pairing, then a reconnect with the bond
BlueZ forgets the board at the start and at the end.
"""
import asyncio
import subprocess
import sys

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

NAME = 'CH592_Minimal'
SVC = '4be30010-9a50-4f00-b4ec-c145188fa468'
VAL = '4be30011-9a50-4f00-b4ec-c145188fa468'

checks = []


def check(ok, text):
    checks.append(ok)
    print(f'{"ok  " if ok else "FAIL"} {text}')


async def find():
    dev = await BleakScanner.find_device_by_name(NAME, timeout=20)
    if dev is None:
        raise RuntimeError(f'{NAME} not found')
    return dev


async def run():
    dev = await find()
    subprocess.run(['bluetoothctl', 'remove', dev.address], capture_output=True)
    dev = await find()
    async with BleakClient(dev, timeout=20) as c:
        svc = c.services.get_service(SVC)
        chr_ = svc.get_characteristic(VAL) if svc else None
        check(chr_ is not None and {'read', 'write', 'notify'} <= set(chr_.properties), 'service and value: read, write, notify')
        desc = [d for d in chr_.descriptors if d.uuid.startswith('00002901')] if chr_ else []
        check(bool(desc) and bytes(await c.read_gatt_descriptor(desc[0].handle)) == b'Value', 'User Description "Value"')

        got = asyncio.Queue()
        await c.start_notify(VAL, lambda _s, d: got.put_nowait(bytes(d)))
        for v in (b'hello', bytes(range(20)), b'\x00'):
            await c.write_gatt_char(VAL, v, response=True)
            try:
                n = await asyncio.wait_for(got.get(), 3)
            except asyncio.TimeoutError:
                n = None
            check(n == v and bytes(await c.read_gatt_char(VAL)) == v, f'write {len(v)} B: notified and read back')
            await asyncio.sleep(0.3)
            while not got.empty():          # BlueZ reports a read as a value change too
                got.get_nowait()
        try:
            await c.write_gatt_char(VAL, bytes(21), response=True)
            check(False, '21 bytes refused')
        except BleakError as e:
            # BlueZ sends more than MTU - 3 (20 B) as a long write, which needs more than the
            # one prepare entry the board has (syscfg.yml)
            check(any(k in str(e).lower() for k in ('0x0d', 'length', 'prepare queue full')), f'21 bytes refused ({e})')
        await c.stop_notify(VAL)

    ok = 0
    for _ in range(5):
        try:
            async with BleakClient(await find(), timeout=20) as c:
                ok += bytes(await c.read_gatt_char(VAL)) == b'\x00'
        except Exception as e:      # noqa: BLE001
            print(f'  cycle: {e!r}')
    check(ok == 5, f'{ok}/5 connect / read / disconnect')

    async with BleakClient(await find(), timeout=20) as c:
        await c.pair()
        check(c.is_connected, 'Just Works pairing')
    await asyncio.sleep(2)
    async with BleakClient(await find(), timeout=20) as c:
        await asyncio.sleep(2)
        info = subprocess.run(['bluetoothctl', 'info', c.address], capture_output=True, text=True).stdout
        check('Paired: yes' in info and bytes(await c.read_gatt_char(VAL)) == b'\x00', 'reconnect with the bond, read')
    subprocess.run(['bluetoothctl', 'remove', dev.address], capture_output=True)


def main():
    try:
        asyncio.run(run())
    except Exception as e:          # noqa: BLE001
        check(False, f'aborted: {e!r}')
    print(f'{sum(checks)}/{len(checks)} checks passed')
    return 0 if all(checks) else 1


if __name__ == '__main__':
    sys.exit(main())
