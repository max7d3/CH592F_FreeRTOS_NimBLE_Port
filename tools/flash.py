#!/usr/bin/env python3
"""Flash the whole image through a WCH-LinkE and check it. For the first time; later update over BLE.

    python3 tools/flash.py PROJECT [--tool openocd|wlink]

PROJECT: the project's folder (its build/full_flash.bin), or a .bin for address 0.

The probe cannot attach while the chip sleeps, ~97 % of the time:
  openocd  WCH's OpenOCD. wchlink.py first catches the chip and halts it. ~25 s. Tested on Linux.
  wlink    the attach is part of the write, so that is repeated up to --tries times (typically 9-91;
           the reset button helps). Then the flash is read back and written again if it differs,
           because wlink also reports "Flash done" after a write with wrong bytes. About a minute.
Which one, and where: config.toml. Both erase the bonds in DataFlash: remove the board from the
phone's list afterwards. Exit code 0: flashed and verified.
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

from config import ROOT, get, program

# ---- OpenOCD ----


def openocd(image, _tries):
    try:
        from wchlink import catch
    except ImportError:
        sys.exit('pyusb is missing: python3 -m pip install -r requirements.txt')
    exe = Path(program(get('flash', 'openocd', 'openocd'), '[flash] openocd'))
    cfg = get('flash', 'openocd_cfg') or 'wch-riscv.cfg'
    for _ in range(3):                  # the first write after an attach can fail
        if not catch(45):
            continue
        r = subprocess.run([exe, '-f', cfg, '-c', 'init', '-c', 'halt', '-c', f'flash write_image erase {{{image.as_posix()}}} 0x0',
                            '-c', f'verify_image {{{image.as_posix()}}} 0x0', '-c', 'wlink_reset_resume', '-c', 'exit'],
                           cwd=exe.parent, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=110)
        lines = [s for s in r.stdout.splitlines() if s.startswith(('wrote', 'verified')) or 'rror' in s or 'mismatch' in s]
        print('\n'.join(lines[:5]) or r.stdout)
        if any(s.startswith('verified') for s in lines):
            return True
    return False


# ---- wlink ----

BLOCK = 256             # larger reads sometimes return data from a wrong address
MARKER = bytes.fromhex('a9bdf9f5')      # WCH's word in the vector table: reads as 0xFFFFFFFF at any address
READS = 8               # a read can fail or return wrong data: a block is bad if none of these matches


def wlink_run(*args, timeout=None):
    exe = program(get('flash', 'wlink', 'wlink'), '[flash] wlink')
    try:
        r = subprocess.run([exe, '--chip', 'CH59X', *map(str, args)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return False, ''
    return r.returncode == 0, r.stdout


def wlink_write(image, tries):
    for i in range(1, tries + 1):
        if 'Flash done' in wlink_run('flash', image)[1]:
            print(f'flashed after {i} tries')
            return True
    return 'Flash done' in wlink_run('flash', '-e', image)[1]       # erase first


def wlink_bad_blocks(image):
    """The addresses of the blocks that do not match the image."""
    data = image.read_bytes()
    data += b'\xff' * (-len(data) % BLOCK)
    bad = []
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder, 'block.bin')
        for addr in range(0, len(data), BLOCK):
            want = data[addr:addr + BLOCK].replace(MARKER, b'\xff' * 4)
            for _ in range(READS):
                out.unlink(missing_ok=True)
                wlink_run('dump', hex(addr), BLOCK, '-o', out, timeout=15)
                if out.exists() and out.read_bytes() == want:
                    break
            else:
                bad.append(addr)
    return bad


def wlink(image, tries):
    for _ in range(6):
        if not wlink_write(image, tries):
            print('no "Flash done"')
            return False
        bad = wlink_bad_blocks(image)
        if not bad:
            print('verified')
            for _ in range(10):         # the reads leave the core halted
                ok, text = wlink_run('reset')
                if ok and 'rror' not in text:
                    return True
            print('the reset failed: press the reset button')
            return True
        print(f'{len(bad)} bad block(s): {", ".join(hex(b) for b in bad[:8])}; flashing again')
    return False


def main():
    ap = argparse.ArgumentParser(formatter_class=argparse.RawDescriptionHelpFormatter, description=__doc__)
    ap.add_argument('project', type=Path)
    ap.add_argument('--tool', choices=('openocd', 'wlink'), default=get('flash', 'tool', 'openocd'))
    ap.add_argument('--tries', type=int, default=150, help='wlink: attempts to attach')
    a = ap.parse_args()
    image = a.project if a.project.exists() else ROOT / a.project
    image = (image / 'build/full_flash.bin' if image.is_dir() else image).resolve()
    if not image.is_file():
        sys.exit(f'{image} does not exist: build the project first (tools/build.py)')
    ok = {'openocd': openocd, 'wlink': wlink}[a.tool](image, a.tries)
    print('done' if ok else 'FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
