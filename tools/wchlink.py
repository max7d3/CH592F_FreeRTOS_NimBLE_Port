#!/usr/bin/env python3
"""Attach to a sleeping CH592 through the WCH-LinkE and halt it.

    python3 tools/wchlink.py [SECONDS]

The probe attaches only while the core is awake (~3 % of the time), so the attach is repeated
over USB without a pause, and the core is halted at once: a halted core stays awake, and OpenOCD
attaches normally afterwards. Takes 1-25 s. Exit code 0: halted.
"""
import sys
import time

import usb.core
import usb.util

CHIP_CH59X = 0x0B
CMD_SPEED, CMD_CONTROL, CMD_DMI = 0x0C, 0x0D, 0x08
DMI_READ, DMI_WRITE = 1, 2
DMCONTROL, DMSTATUS = 0x10, 0x11
HALTREQ = 0x80000001
ALLHALTED = 1 << 9


class Link:
    def __init__(self):
        self.dev = usb.core.find(idVendor=0x1A86, idProduct=0x8010)
        if self.dev is None:
            sys.exit('no WCH-LinkE in RV mode')
        try:
            if self.dev.is_kernel_driver_active(0):
                self.dev.detach_kernel_driver(0)
        except (NotImplementedError, usb.core.USBError):
            pass
        usb.util.claim_interface(self.dev, 0)
        try:
            while True:                 # answers left over from an earlier program
                self.dev.read(0x81, 64, 5)
        except usb.core.USBError:
            pass

    def command(self, cmd, *payload):
        self.dev.write(0x01, bytes([0x81, cmd, len(payload), *payload]), 2000)
        return bytes(self.dev.read(0x81, 64, 2000))

    def attach(self):
        """The chip family and id, or None."""
        self.command(CMD_SPEED, CHIP_CH59X, 0x01)
        r = self.command(CMD_CONTROL, 0x02)
        return r[3:] if r[0] == 0x82 and len(r) == 8 else None

    def dmi(self, op, addr, data=0):
        r = self.command(CMD_DMI, addr, *data.to_bytes(4, 'big'), op)
        return int.from_bytes(r[4:8], 'big') if r[0] == 0x82 and len(r) == 9 else None

    def halt(self):
        for _ in range(20):
            self.dmi(DMI_WRITE, DMCONTROL, HALTREQ)
            status = self.dmi(DMI_READ, DMSTATUS)
            if status not in (None, 0xFFFFFFFF) and status & ALLHALTED:
                return True
        return False

    def close(self):
        usb.util.release_interface(self.dev, 0)
        usb.util.dispose_resources(self.dev)


def catch(seconds):
    link, start, tries = Link(), time.monotonic(), 0
    try:
        while time.monotonic() - start < seconds:
            tries += 1
            chip = link.attach()
            if chip is not None and link.halt():
                print(f'halted: chip id {chip[1:].hex()}, {tries} tries, {time.monotonic() - start:.1f} s')
                return True
        print(f'not caught: {tries} tries, {seconds:.0f} s')
        return False
    finally:
        link.close()


if __name__ == '__main__':
    sys.exit(0 if catch(float(sys.argv[1]) if len(sys.argv) > 1 else 45) else 1)
