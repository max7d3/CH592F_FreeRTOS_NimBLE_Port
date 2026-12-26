#!/usr/bin/env python3
"""Board test of led_button_demo (src/app_ble.h), from a Linux PC (BlueZ, bleak).

    python3 tools/board_test.py [--show] [--out FILE]
    python3 tools/board_test.py --button 60

Phases, in this order:
  find     the board by its names (CH592_NimBLE_RTOS / CH592_RTOS)
  gatt     the service: rate and blink (read, write), button (read, notify),
           their User Descriptions; the button reads 1 (released)
  values   rates 1..10 and blink 0 / 1 written and read back
  errors   values out of range -> 0x13, wrong lengths -> 0x0D; the values are
           unchanged afterwards
  notify   subscribed to the button for 3 s without a press: no notification
  burst    200 writes in a row: each one accepted, or refused with 0x11 (the
           LED task's queue is full)
  cycles   10 x connect / read / disconnect
  pair     Just Works pairing; subscribe to the button, which stores its CCCD;
           reconnect: encrypted with the bond
  repair   the PC forgets the bond and pairs again; the board replaces its bond
  show     (--show) the LED at 1, 5, 10 Hz, steady on, back to 1 Hz

--button SECONDS runs another sequence: find, connect, pair, subscribe to the
button, collect the notifications for SECONDS while somebody presses and
releases the BOOT button. Checks: at least 2 notifications of 1 byte (0 / 1),
alternating, the first one 0 (a press); the button reads the last one.

A measurement build has the test characteristic 7e1b001f-... (this project does
not): its stack peaks, malloc arena, RNG seed and counters are checked too.
"""
import argparse
import asyncio
import datetime as dt
import os
import re
import struct
import subprocess
import sys
import time

from bleak import BleakClient, BleakScanner

NAMES = ('CH592_NimBLE_RTOS', 'CH592_RTOS')
BASE = '7e1b00{:02x}-c592-4f72-8a3b-6b1e5d0c4a00'
UUID_SVC = BASE.format(0x10)
UUID_RATE = BASE.format(0x11)
UUID_BLINK = BASE.format(0x12)
UUID_BUTTON = BASE.format(0x13)
UUID_TEST = BASE.format(0x1f)       # measurement build only
UUID_USER_DESC = '00002901-0000-1000-8000-00805f9b34fb'

# the fields of the test characteristic, with their struct formats
TEST = [('uptime_ms', 'I'), ('ble_free', 'H'), ('led_free', 'H'), ('idle_free', 'H'), ('isr_used', 'H'),
        ('arena_peak', 'H'), ('arena_size', 'H'), ('rng_seeded', 'B'), ('rng_attempts', 'B'),
        ('encrypted', 'B'), ('bonds', 'B'), ('store_errors', 'H'), ('led_cmds', 'H'), ('rng_generates', 'I'),
        ('ble_size', 'H'), ('led_size', 'H'), ('idle_size', 'H'), ('isr_size', 'H'),
        ('btn_changes', 'H'), ('notify_tx', 'H'), ('notify_err', 'H'), ('disc_reason', 'H'), ('disc_count', 'H'),
        ('store_writes', 'H'), ('store_deferred', 'H'), ('store_forced', 'H'),
        ('pa_init', 'I'), ('pb_init', 'I'), ('pa_chg', 'I'), ('pb_chg', 'I'), ('pa_now', 'I'), ('pb_now', 'I'),
        ('rtc_dmin', 'I'), ('rtc_dmax', 'I'), ('rtc_stalls', 'H')]
TEST_FMT = '<' + ''.join(t for _, t in TEST)


class Log:
    def __init__(self, path):
        self.lines = []
        self.path = path

    def __call__(self, text=''):
        line = f'{dt.datetime.now():%H:%M:%S.%f}'[:-3] + ' ' + text
        print(line, flush=True)
        self.lines.append(line)

    def save(self):
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        with open(self.path, 'w') as f:
            f.write('\n'.join(self.lines) + '\n')
        print(f'log: {self.path}')


def bluez_forget(log):
    """Remove the board and its bond from BlueZ."""
    try:
        r = subprocess.run(['bluetoothctl', 'devices'], capture_output=True, text=True, timeout=10)
    except Exception as e:      # noqa: BLE001
        log(f'bluetoothctl devices failed: {e}')
        return
    for line in r.stdout.splitlines():
        m = re.match(r'Device ([0-9A-F:]{17}) (.*)', line.strip())
        if m and m.group(2) in NAMES:
            subprocess.run(['bluetoothctl', 'remove', m.group(1)], capture_output=True, text=True, timeout=10)
            log(f'bluetoothctl remove {m.group(1)}')


def link_flags(addr):
    """Return the line of `hcitool con` for addr, with the flags AUTH and ENCRYPT, or None."""
    try:
        r = subprocess.run(['hcitool', 'con'], capture_output=True, text=True, timeout=5)
    except Exception:       # noqa: BLE001
        return None
    for line in r.stdout.splitlines():
        if addr.upper() in line.upper():
            return line.strip()
    return None


def att_error(e):
    """Return the ATT error code of a bleak / BlueZ exception, or its text if there is none."""
    s = str(e)
    m = re.search(r'ATT error: (0x[0-9a-fA-F]{2})', s)
    if m:
        return int(m.group(1), 16)
    m = re.search(r'BleakGATTProtocolErrorCode\.\w+: (\d+)>', s)     # bleak >= 3
    if m:
        return int(m.group(1))
    if 'Invalid Length' in s:
        return 0x0D
    return s


async def find(log, timeout):
    seen = {}

    def match(d, a):
        name = a.local_name or d.name
        if name in NAMES:
            seen.setdefault(d.address, set()).add(name)
            return True
        return False

    log(f'scanning for up to {timeout:.0f} s ...')
    dev = await BleakScanner.find_device_by_filter(match, timeout=timeout, scanning_mode='active')
    if dev is not None:
        log(f'found {dev.address}, names seen: {sorted(seen.get(dev.address, []))}')
    return dev


async def disconnect(client, log):
    """Disconnect. Errors are only logged, because BlueZ's D-Bus link can end with an EOFError."""
    try:
        await client.disconnect()
    except Exception as e:      # noqa: BLE001
        log(f'  disconnect raised {type(e).__name__}: {e} (ignored)')


async def run(args, log, checks):
    test = {'chr': False}

    def check(ok, text):
        checks.append((bool(ok), text))
        log(f'  {"ok  " if ok else "FAIL"} {text}')

    async def read_u8(client, uuid):
        return bytes(await client.read_gatt_char(uuid))

    async def write(client, uuid, data):
        try:
            await client.write_gatt_char(uuid, data, response=True)
            return 0
        except Exception as e:      # noqa: BLE001
            return att_error(e)

    async def read_test(client, what):
        if not test['chr']:
            return None
        t = dict(zip([n for n, _ in TEST], struct.unpack_from(TEST_FMT, bytes(await client.read_gatt_char(UUID_TEST)))))
        log(f'  test ({what}): uptime {t["uptime_ms"] / 1000:.1f} s; stack free: ble {t["ble_free"] * 4} of {t["ble_size"]} B, '
            f'led {t["led_free"] * 4} of {t["led_size"]} B, idle {t["idle_free"] * 4} of {t["idle_size"]} B; '
            f'interrupt stack {t["isr_used"]} of {t["isr_size"]} B used; arena {t["arena_peak"]} of {t["arena_size"]} B; '
            f'rng seeded {t["rng_seeded"]} ({"application" if t["rng_seeded"] == 1 else "time" if t["rng_seeded"] == 2 else "?"}), '
            f'callback calls {t["rng_attempts"]}, requests {t["rng_generates"]}; encrypted {t["encrypted"]}; '
            f'bonds {t["bonds"]}, store errors {t["store_errors"]}; LED commands {t["led_cmds"]}; '
            f'button changes {t["btn_changes"]}, notifications {t["notify_tx"]} sent / {t["notify_err"]} failed; '
            f'disconnects {t["disc_count"]} (last reason 0x{t["disc_reason"]:03x}); store writes {t["store_writes"]}, '
            f'deferred {t["store_deferred"]}, forced {t["store_forced"]}')
        return t

    async def connect(dev):
        client = BleakClient(dev, timeout=args.timeout)
        await client.connect()
        return client

    bluez_forget(log)
    dev = await find(log, args.find)
    if dev is None:
        check(False, 'board found by name')
        return checks
    check(True, 'board found by name')

    # ---- gatt, values, errors, notify, burst ----
    log('===== gatt')
    client = await connect(dev)
    try:
        svc = client.services.get_service(UUID_SVC)
        check(svc is not None, 'the sample service')
        chars = {c.uuid: c for c in svc.characteristics} if svc else {}
        test['chr'] = UUID_TEST in chars
        log(f'  measurement build: {"yes" if test["chr"] else "no (release image)"}')
        for uuid, name, props in ((UUID_RATE, 'blink rate', {'read', 'write'}), (UUID_BLINK, 'blink', {'read', 'write'}),
                                  (UUID_BUTTON, 'button', {'read', 'notify'})):
            c = chars.get(uuid)
            check(c is not None and set(c.properties) >= props, f'{name}: {" + ".join(sorted(props))} ({c.properties if c else None})')
            d = [x for x in (c.descriptors if c else []) if x.uuid == UUID_USER_DESC]
            text = bytes(await client.read_gatt_descriptor(d[0].handle)).decode() if d else None
            check(bool(text), f'{name}: User Description "{text}"')
        btn = await read_u8(client, UUID_BUTTON)
        check(btn == b'\x01', f'button reads {list(btn)} (1 = released; nobody may press it during this run)')
        t0 = await read_test(client, 'start')
        if t0:
            check(t0['rng_seeded'] == 2 and t0['rng_attempts'] == 0, 'RNG seeded from the time (no entropy callback)')

        log('===== values')
        rate0 = (await read_u8(client, UUID_RATE))
        blink0 = (await read_u8(client, UUID_BLINK))
        log(f'  at start: rate {list(rate0)}, blink {list(blink0)}')
        check(len(rate0) == 1 and 1 <= rate0[0] <= 10, 'rate is 1 byte, 1..10')
        check(len(blink0) == 1 and blink0[0] in (0, 1), 'blink is 1 byte, 0 or 1')
        bad = []
        for hz in range(1, 11):
            rc = await write(client, UUID_RATE, bytes([hz]))
            back = (await read_u8(client, UUID_RATE))[0]
            if rc != 0 or back != hz:
                bad.append((hz, rc, back))
        check(not bad, f'rates 1..10 written and read back{": " + str(bad) if bad else ""}')
        for b in (0, 1):
            rc = await write(client, UUID_BLINK, bytes([b]))
            back = (await read_u8(client, UUID_BLINK))[0]
            check(rc == 0 and back == b, f'blink {b}: answered {rc}, reads {back}')

        log('===== errors')
        await write(client, UUID_RATE, bytes([4]))
        for uuid, data, want, what in ((UUID_RATE, b'\x00', 0x13, 'rate 0'), (UUID_RATE, b'\x0b', 0x13, 'rate 11'),
                                       (UUID_RATE, b'\xff', 0x13, 'rate 255'), (UUID_RATE, b'\x01\x02', 0x0D, 'rate, 2 bytes'),
                                       (UUID_RATE, b'', 0x0D, 'rate, 0 bytes'), (UUID_BLINK, b'\x02', 0x13, 'blink 2'),
                                       (UUID_BLINK, b'\x01\x00', 0x0D, 'blink, 2 bytes')):
            rc = await write(client, uuid, data)
            check(rc == want, f'{what}: answered {rc if isinstance(rc, int) else repr(rc)} (expected 0x{want:02X})')
        check((await read_u8(client, UUID_RATE))[0] == 4 and (await read_u8(client, UUID_BLINK))[0] == 1,
              'the values unchanged after the refused writes (rate 4, blink 1)')

        log('===== notify')
        got = []
        await client.start_notify(UUID_BUTTON, lambda _c, data: got.append(bytes(data)))
        await asyncio.sleep(3.0)
        await client.stop_notify(UUID_BUTTON)
        check(not got, f'subscribed 3 s, no press: {len(got)} notifications {[list(g) for g in got][:5]}')
        check(client.is_connected and (await read_u8(client, UUID_BUTTON)) == b'\x01', 'unsubscribed; button still reads 1')

        log('===== burst')
        t = time.time()
        rcs = [await write(client, UUID_RATE, bytes([1 + i % 10])) for i in range(200)]
        full = sum(1 for r in rcs if r == 0x11)
        other = [r for r in rcs if r not in (0, 0x11)]
        log(f'  200 writes in {time.time() - t:.1f} s: {rcs.count(0)} accepted, {full} queue full (0x11), other {other[:3]}')
        check(not other, 'every burst write answered (accepted or 0x11)')
        check(client.is_connected, 'still connected after the burst')
        await read_test(client, 'after the burst')
    finally:
        await disconnect(client, log)

    # ---- cycles ----
    log('===== cycles')
    ok = 0
    for i in range(10):
        try:
            c = await connect(dev)
            v = await read_u8(c, UUID_RATE)
            await disconnect(c, log)
            ok += len(v) == 1
        except Exception as e:      # noqa: BLE001
            log(f'  cycle {i + 1}: {type(e).__name__}: {e}')
        await asyncio.sleep(0.5)
    check(ok == 10, f'{ok}/10 connect / read / disconnect')

    # ---- pair ----
    log('===== pair')
    client = await connect(dev)
    try:
        try:
            await client.pair()
            paired = True
        except Exception as e:      # noqa: BLE001
            log(f'  pair() raised {type(e).__name__}: {e}')
            paired = False
        await asyncio.sleep(1.0)
        flags = link_flags(dev.address)
        log(f'  hcitool con: {flags}')
        check(paired and flags is not None and 'ENCRYPT' in flags, 'paired, the link encrypted')
        # bonded, so the CCCD goes to the bond store in DataFlash
        await client.start_notify(UUID_BUTTON, lambda _c, _d: None)
        await asyncio.sleep(1.0)
        check(client.is_connected, 'subscribed to the button while bonded (the CCCD goes to the store)')
        t1 = await read_test(client, 'paired')
        if t1:
            check(t1['encrypted'] == 1 and t1['bonds'] >= 1 and t1['store_errors'] == 0, 'board: encrypted, the bond stored')
    finally:
        await disconnect(client, log)
    await asyncio.sleep(3.0)        # for the bond store (it writes 20 ms after the last change) and the link
    client = await connect(dev)
    try:
        await asyncio.sleep(1.5)
        flags = link_flags(dev.address)
        log(f'  reconnect, hcitool con: {flags}')
        check(flags is not None and 'ENCRYPT' in flags, 'reconnect: encrypted with the bond')
        check(len(await read_u8(client, UUID_RATE)) == 1, 'reconnect: reads work')
        await read_test(client, 'reconnected')
    finally:
        await disconnect(client, log)

    # ---- repair ----
    log('===== repair')
    bluez_forget(log)
    await asyncio.sleep(1.0)
    dev2 = await find(log, args.find)
    if dev2 is None:
        check(False, 'found again after forgetting')
    else:
        client = await connect(dev2)
        try:
            try:
                await client.pair()
                paired = True
            except Exception as e:      # noqa: BLE001
                log(f'  pair() raised {type(e).__name__}: {e}')
                paired = False
            await asyncio.sleep(1.0)
            flags = link_flags(dev2.address)
            log(f'  hcitool con: {flags}')
            check(paired and flags is not None and 'ENCRYPT' in flags, 'paired again (the board replaced its bond)')
            t2 = await read_test(client, 'paired again')
            if t2:
                check(t2['bonds'] == t1['bonds'] if t1 else True, f'board: still {t2["bonds"]} bond(s) (replaced, not added)')

            if args.show:
                log('===== show: watch the LED')
                for data, uuid, what in ((b'\x01', UUID_RATE, '1 Hz'), (b'\x05', UUID_RATE, '5 Hz'),
                                         (b'\x0a', UUID_RATE, '10 Hz'), (b'\x00', UUID_BLINK, 'steady ON'),
                                         (b'\x01', UUID_BLINK, 'blinking again, 10 Hz'), (b'\x01', UUID_RATE, '1 Hz')):
                    await write(client, uuid, data)
                    log(f'  LED: {what}')
                    await asyncio.sleep(4.0)

            # back to the defaults
            await write(client, UUID_RATE, b'\x01')
            await write(client, UUID_BLINK, b'\x01')
            t3 = await read_test(client, 'end')
            if t3:
                check(t3['ble_free'] * 4 >= 256, f'NimBLE task: {t3["ble_size"] - t3["ble_free"] * 4} of {t3["ble_size"]} B used (>= 256 B left)')
                check(t3['led_free'] * 4 >= 128, f'LED task: {t3["led_size"] - t3["led_free"] * 4} of {t3["led_size"]} B used (>= 128 B left)')
                check(t3['idle_free'] * 4 >= 32, f'idle task: {t3["idle_size"] - t3["idle_free"] * 4} of {t3["idle_size"]} B used (>= 32 B left)')
                check(t3['isr_used'] + 256 <= t3['isr_size'], f'interrupt stack: {t3["isr_used"]} of {t3["isr_size"]} B used')
                check(t3['arena_peak'] <= t3['arena_size'], f'malloc arena: {t3["arena_peak"]} of {t3["arena_size"]} B')
                check(t0 is None or t3['uptime_ms'] > t0['uptime_ms'], 'no reset during the run (uptime kept growing)')
        finally:
            await disconnect(client, log)
    bluez_forget(log)
    return checks


async def run_button(args, log, checks):
    """--button: pair, subscribe, collect the notifications of the presses."""
    def check(ok, text):
        checks.append((bool(ok), text))
        log(f'  {"ok  " if ok else "FAIL"} {text}')

    bluez_forget(log)
    dev = await find(log, args.find)
    if dev is None:
        check(False, 'board found by name')
        return checks
    check(True, 'board found by name')

    lost = []
    closing = []        # set before the own disconnect, which calls on_lost() too

    def on_lost(_c):
        if not closing:
            lost.append(time.time())
            log('  DISCONNECTED (the link dropped)')

    client = BleakClient(dev, timeout=args.timeout, disconnected_callback=on_lost)
    await client.connect()
    try:
        svc = client.services.get_service(UUID_SVC)
        chars = {c.uuid: c for c in svc.characteristics} if svc else {}
        measure = UUID_TEST in chars

        try:
            await client.pair()
        except Exception as e:      # noqa: BLE001
            log(f'  pair() raised {type(e).__name__}: {e}')
        await asyncio.sleep(1.0)
        flags = link_flags(dev.address)
        log(f'  hcitool con: {flags}')
        check(flags is not None and 'ENCRYPT' in flags, 'paired, the link encrypted')

        start = bytes(await client.read_gatt_char(UUID_BUTTON))
        check(start == b'\x01', f'button reads {list(start)} before the presses (1 = released)')

        got = []
        t0 = time.time()

        def on_notify(_c, data):
            got.append((time.time() - t0, bytes(data)))
            log(f'  notification at {time.time() - t0:5.1f} s: {list(data)} ({"pressed" if data == b"\x00" else "released" if data == b"\x01" else "?"})')

        await client.start_notify(UUID_BUTTON, on_notify)
        log(f'===== button: subscribed; PRESS AND RELEASE THE BOOT BUTTON a few times in the next {args.button:.0f} s')
        end_at = time.time() + args.button
        while time.time() < end_at and not lost:
            await asyncio.sleep(0.2)
        if lost:
            log(f'  the link dropped {lost[0] - t0:.1f} s after subscribing; {len(got)} notifications before')
            check(False, 'the link stayed up during the presses')
            if measure:
                await asyncio.sleep(2.0)
                c2 = BleakClient(dev, timeout=args.timeout)
                await c2.connect()
                try:
                    t = dict(zip([n for n, _ in TEST], struct.unpack_from(TEST_FMT, bytes(await c2.read_gatt_char(UUID_TEST)))))
                    log(f'  after reconnecting: {t}')
                finally:
                    await disconnect(c2, log)
            return checks
        await client.stop_notify(UUID_BUTTON)

        values = [d for _, d in got]
        check(len(values) >= 2, f'{len(values)} notifications (>= 2: a press and a release)')
        check(all(len(v) == 1 and v[0] in (0, 1) for v in values), 'each 1 byte, 0 or 1')
        check(all(values[i] != values[i + 1] for i in range(len(values) - 1)), 'alternating (press, release, press, ...)')
        check(not values or values[0] == b'\x00', 'the first one is a press (0)')
        end = bytes(await client.read_gatt_char(UUID_BUTTON))
        check(not values or end == values[-1], f'button reads {list(end)} at the end = the last notified')
        if values:
            gaps = [round(got[i + 1][0] - got[i][0], 2) for i in range(len(got) - 1)]
            log(f'  times between notifications, s: {gaps}')

        if measure:
            t = dict(zip([n for n, _ in TEST], struct.unpack_from(TEST_FMT, bytes(await client.read_gatt_char(UUID_TEST)))))
            log(f'  test: stack free: ble {t["ble_free"] * 4} of {t["ble_size"]} B, led {t["led_free"] * 4} of {t["led_size"]} B, '
                f'idle {t["idle_free"] * 4} of {t["idle_size"]} B; interrupt stack {t["isr_used"]} of {t["isr_size"]} B; '
                f'arena {t["arena_peak"]} of {t["arena_size"]} B; bonds {t["bonds"]}, store errors {t["store_errors"]}; '
                f'encrypted {t["encrypted"]}; uptime {t["uptime_ms"] / 1000:.1f} s; button changes {t["btn_changes"]}, '
                f'notifications {t["notify_tx"]} sent / {t["notify_err"]} failed; store writes {t["store_writes"]}, '
                f'deferred {t["store_deferred"]}, forced {t["store_forced"]}')
            check(t['btn_changes'] == len(values) and t['notify_err'] == 0,
                  f'board: {t["btn_changes"]} changes, {t["notify_tx"]} notifications sent, {t["notify_err"]} failed; the PC got {len(values)}')
            check(t['ble_free'] * 4 >= 256, f'NimBLE task: {t["ble_size"] - t["ble_free"] * 4} of {t["ble_size"]} B used (>= 256 B left)')
            check(t['arena_peak'] <= t['arena_size'], f'malloc arena: {t["arena_peak"]} of {t["arena_size"]} B')
            check(t['store_errors'] == 0 and t['bonds'] >= 1, f'bond store: {t["bonds"]} bond(s), {t["store_errors"]} errors')
    finally:
        closing.append(True)
        await disconnect(client, log)
    bluez_forget(log)
    return checks


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--show', action='store_true', help='walk the LED through its modes at the end')
    ap.add_argument('--button', type=float, default=0, metavar='SECONDS',
                    help='instead of the run: pair, subscribe, collect button notifications for SECONDS')
    ap.add_argument('--find', type=float, default=20.0, help='scan timeout, s')
    ap.add_argument('--timeout', type=float, default=20.0, help='connect timeout, s')
    ap.add_argument('--out', default=None, help='log file (default results/test_<time>.txt)')
    args = ap.parse_args()
    out = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'results',
                                   f'test_{dt.datetime.now():%Y%m%d_%H%M%S}.txt')
    log = Log(os.path.normpath(out))
    checks = []
    try:
        asyncio.run(run_button(args, log, checks) if args.button > 0 else run(args, log, checks))
    except KeyboardInterrupt:
        log('interrupted')
        checks.append((False, 'interrupted'))
    except Exception as e:      # noqa: BLE001
        log(f'error: {type(e).__name__}: {e}')
        checks.append((False, f'{type(e).__name__}: {e}'))
    n_ok = sum(1 for ok, _ in checks if ok)
    log(f'{n_ok}/{len(checks)} checks passed: {"PASSED" if n_ok == len(checks) else "FAILED"}')
    for ok, text in checks:
        if not ok:
            log(f'  FAIL {text}')
    log.save()
    sys.exit(0 if n_ok == len(checks) else 1)


if __name__ == '__main__':
    main()
