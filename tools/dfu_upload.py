#!/usr/bin/env python3
"""Update a board over BLE from a PC (Linux, BlueZ; pip install bleak).

    python3 tools/dfu_upload.py <project>/build/update.img [--app NAME_OR_ADDRESS]

--app: the name or address of the running application, which is asked to start
the DFU app first (src/ota.h). Without it the board must already run the DFU
app ("CH592_DFU"); the first one found is updated. The protocol is SMP, as in
nRF Connect Device Manager.
"""
import argparse
import asyncio
import hashlib
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

SVC = '8d53dc1d-1db7-4cd3-868b-8a527460aa84'
CHR = 'da2e7828-fbce-4e01-ae9e-261174997c48'
OTA_REQUEST = '46d56f4a-d566-4d52-9926-951a9415abca'     # in the application, src/ota.h
OS, IMAGE = 0, 1
READ, WRITE = 0, 2
RC = {1: 'flash error', 3: 'not an image for this device (header or product word)', 6: 'no upload running', 8: 'not supported'}


def enc(v):
    def head(t, n):
        for size, code in ((24, None), (1 << 8, '>BB'), (1 << 16, '>BH'), (1 << 32, '>BI')):
            if n < size:
                return bytes([t << 5 | n]) if code is None else struct.pack(code, t << 5 | {'B': 24, 'H': 25, 'I': 26}[code[-1]], n)
    if isinstance(v, bool):
        return b'\xf5' if v else b'\xf4'
    if isinstance(v, int):
        return head(0, v)
    if isinstance(v, bytes):
        return head(2, len(v)) + v
    if isinstance(v, str):
        return head(3, len(v)) + v.encode()
    return head(5, len(v)) + b''.join(enc(k) + enc(x) for k, x in v.items())


def dec(b, i=0):
    t, n = b[i] >> 5, b[i] & 31
    i += 1
    if t == 7:
        return {20: False, 21: True}.get(n), i
    if n >= 24:
        size = 1 << (n - 24)
        n, i = int.from_bytes(b[i:i + size], 'big'), i + size
    if t == 0:
        return n, i
    if t in (2, 3):
        return (b[i:i + n] if t == 2 else b[i:i + n].decode()), i + n
    out = []
    for _ in range(n * (2 if t == 5 else 1)):
        v, i = dec(b, i)
        out.append(v)
    return (dict(zip(out[::2], out[1::2])) if t == 5 else out), i


class Smp:
    def __init__(self, client):
        self.c, self.seq, self.waiting = client, 0, {}

    def on_notify(self, _, data):
        if data[6] not in self.waiting:
            return
        # The board answers in order, so an earlier answer still missing is lost (no free
        # buffer on the board). This one has the current offset and stands in for it.
        for seq in list(self.waiting):
            fut = self.waiting.pop(seq)
            if not fut.done():
                fut.set_result(dec(bytes(data[8:]))[0])
            if seq == data[6]:
                break

    async def send(self, op, group, cmd, args=None):
        """Send a request; the returned future gets the answer."""
        self.seq = (self.seq + 1) & 0xFF
        fut = self.waiting[self.seq] = asyncio.get_running_loop().create_future()
        body = enc(args or {})
        await self.c.write_gatt_char(CHR, struct.pack('>BBHHBB', op, 0, len(body), group, self.seq, cmd) + body, response=False)
        return fut

    async def ask(self, op, group, cmd, args=None, timeout=5):
        return await asyncio.wait_for(await self.send(op, group, cmd, args), timeout)


def check(r):
    if r.get('rc', 0) != 0:
        sys.exit(f'the board refused: rc {r["rc"]}, {RC.get(r["rc"], "?")}')
    return r


async def upload(smp, img, mtu, window):
    room = mtu - 3 - 8 - 32                 # ATT header, SMP header, the CBOR around the data
    first = {'len': len(img), 'off': 0, 'sha': hashlib.sha256(img).digest(), 'data': img[:room - 50]}
    t0 = time.monotonic()
    r = check(await smp.ask(WRITE, IMAGE, 1, first, 40))
    done = sent = r['off']
    waiting, shown, lost = [], -1, 0
    while done < len(img):
        while sent < len(img) and len(waiting) < window:
            data = img[sent:sent + room]
            waiting.append((sent + len(data), await smp.send(WRITE, IMAGE, 1, {'off': sent, 'data': data})))
            sent += len(data)
        want, fut = waiting.pop(0)
        try:
            r = check(await asyncio.wait_for(fut, 5))
        except asyncio.TimeoutError:
            r = {'off': done}
        done = r['off']
        if done < want:                     # something got lost: drop the window, continue at the board's offset
            lost += 1
            if lost > 20:
                sys.exit('too many lost packets')
            await asyncio.gather(*(asyncio.wait([f], timeout=1) for _, f in waiting))
            waiting, sent = [], done
        pct = 100 * done // len(img)
        if pct // 5 != shown:
            shown = pct // 5
            print(f'\r  {pct:3d} %', end='', flush=True)
    t = time.monotonic() - t0
    print(f'\r  {len(img)} B in {t:.1f} s ({len(img) / t / 1000:.1f} kB/s), {lost} resend(s)')
    if r.get('match') is not True:
        sys.exit('the board says the image is wrong (CRC): try again')


async def main():
    ap = argparse.ArgumentParser(formatter_class=argparse.RawDescriptionHelpFormatter, description=__doc__)
    ap.add_argument('image')
    ap.add_argument('--window', type=int, default=4, help='requests sent before the first answer')
    ap.add_argument('--app', metavar='NAME_OR_ADDRESS', help='the application to update')
    a = ap.parse_args()
    with open(a.image, 'rb') as f:
        img = f.read()
    if img[:4] != bytes.fromhex('3db8f396'):
        sys.exit(f'{a.image} is not an image (tools/build.py writes the .img)')
    v = struct.unpack_from('<BBH', img, 20)
    print(f'{a.image}: version {v[0]}.{v[1]}.{v[2]}, {len(img)} B')

    dfu = None
    if a.app:
        dev = await BleakScanner.find_device_by_filter(
            lambda d, ad: a.app.upper() == d.address or a.app == ad.local_name, timeout=20)
        if dev is None:
            sys.exit(f'{a.app} not found')
        # the DFU app's address: the application's with its last byte + 1
        dfu = f'{dev.address[:-2]}{(int(dev.address[-2:], 16) + 1) & 0xFF:02X}'
        async with BleakClient(dev, timeout=20) as c:
            await c.write_gatt_char(OTA_REQUEST, b'\xdf', response=True)
            await asyncio.sleep(0.5)
        print(f'{dev.address} {dev.name}: asked for an update')

    dev = await BleakScanner.find_device_by_filter(
        lambda d, ad: d.address == dfu if dfu else SVC in ad.service_uuids, timeout=20)
    if dev is None:
        sys.exit('no DFU app found')
    async with BleakClient(dev, timeout=20) as c:
        smp = Smp(c)
        if hasattr(c._backend, '_acquire_mtu'):
            await c._backend._acquire_mtu()     # BlueZ: mtu_size is 23 until this call
        print(f'{dev.address} {dev.name}, MTU {c.mtu_size}')
        await c.start_notify(CHR, smp.on_notify)
        check(await smp.ask(READ, IMAGE, 0))
        await upload(smp, img, c.mtu_size, a.window)
        check(await smp.ask(WRITE, OS, 5))
    print('done: the board starts the new app')


if __name__ == '__main__':
    asyncio.run(main())
