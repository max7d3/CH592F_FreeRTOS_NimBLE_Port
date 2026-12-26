#!/usr/bin/env python3
"""Build the examples: the update and the image for the first flash.

    python3 tools/build.py [PROJECT ...] [--version 1.2.3] [--clean] [-v]

Without PROJECT: all examples. The DFU app is built too, because the first flash needs it.
Results, in the project's build/:
  update.img            the update, for tools/dfu_upload.py or nRF Connect Device Manager
  full_flash.bin, .hex  stage-0 + the application + the DFU app, for the first flash
  firmware.elf, .map    the application alone, for a debugger. It has no image header: flashed by
                        itself it does not start
What is compiled, and how: port.toml and the project's project.toml. The tools' paths: config.toml.
"""
import argparse
import hashlib
import os
import re
import shutil
import struct
import subprocess
import sys
import tomllib
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from config import ROOT, gcc_tool

TOOLS = ROOT / 'tools'
DEF = dict(re.findall(r'#define (IMG_\w+)\s+(0x[0-9A-Fa-f]+|\d+)u', (ROOT / 'boot/image.h').read_text()))
APP, DFU, MAGIC, HDR, PRODUCT = (int(DEF['IMG_' + n], 0) for n in ('APP_ADDR', 'DFU_ADDR', 'MAGIC', 'HDR_SIZE', 'PRODUCT'))
SYSCFG = 'build/include/syscfg/syscfg.h'


def run(command, cwd, verbose=False):
    command = [str(c) for c in command]
    if verbose:
        print(' '.join(command))
    r = subprocess.run(command, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if r.returncode != 0:
        sys.exit(f'{r.stdout}\nfailed: {" ".join(command[-3:])}')
    return r.stdout


def settings(project):
    """port.toml, with the project's lists added."""
    port = tomllib.loads((TOOLS / 'port.toml').read_text(encoding='utf-8'))
    own = tomllib.loads((project / 'project.toml').read_text(encoding='utf-8'))
    for key in ('sources', 'exclude', 'include_dirs', 'defines', 'cflags', 'ldflags'):
        port[key] += own.get(key, [])
    return port


def find_sources(project, cfg):
    found = set()
    for entry in cfg['sources']:
        path = project / entry
        if not path.exists():
            sys.exit(f'{project.name}: {entry} does not exist')
        found |= {path} if path.is_file() else {f for f in path.rglob('*') if f.suffix in ('.c', '.S')}
    return sorted(f for f in (p.relative_to(project) for p in found) if f.as_posix() not in cfg['exclude'])


def up_to_date(project, obj):
    """Whether the object is newer than everything it was made from (the compiler's .d file)."""
    deps = (project / obj).with_suffix('.d')
    if not (project / obj).exists() or not deps.exists():
        return False
    made = (project / obj).stat().st_mtime
    names = deps.read_text().replace('\\\n', ' ').split(': ', 1)[1].split()
    return all((project / n).exists() and (project / n).stat().st_mtime < made for n in names)


def compile_all(project, cfg, jobs, verbose):
    """Compile what has changed; returns the objects."""
    cc = [gcc_tool('gcc'), *cfg['cpu'], *cfg['cflags'], *('-D' + d for d in cfg['defines']), *('-I' + d for d in cfg['include_dirs'])]
    stamp = project / 'build/flags.txt'     # other flags or another compiler: compile everything again
    if not stamp.exists() or stamp.read_text() != '\n'.join(cc):
        shutil.rmtree(project / 'build/obj', ignore_errors=True)
    sources = find_sources(project, cfg)
    objects = [Path('build/obj', s.as_posix().removeprefix('../') + '.o') for s in sources]
    todo = [(s, o) for s, o in zip(sources, objects) if not up_to_date(project, o)]
    print(f'{project.name}: {len(todo)} of {len(sources)} files to compile', flush=True)

    def one(job):
        source, obj = job
        (project / obj).parent.mkdir(parents=True, exist_ok=True)
        # relative paths with /: they are in the image, in the asserts' __FILE__
        command = [*cc, '-MMD', '-c', source.as_posix(), '-o', obj.as_posix()]
        if verbose:
            print(' '.join(command))
        r = subprocess.run(command, cwd=project, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.stdout:
            print(r.stdout, end='', flush=True)
        if r.returncode != 0:
            (project / obj).unlink(missing_ok=True)
        return r.returncode == 0

    with ThreadPoolExecutor(jobs) as pool:
        if not all(list(pool.map(one, todo))):
            sys.exit(f'{project.name}: the build failed')
    stamp.parent.mkdir(exist_ok=True)
    stamp.write_text('\n'.join(cc))
    return objects


def build(project, jobs, verbose):
    """Build one project; returns the code."""
    cfg = settings(project)
    print(run([sys.executable, TOOLS / 'gen_syscfg.py', '../device/nimble', 'syscfg.yml', SYSCFG], project, verbose), end='')
    objects = compile_all(project, cfg, jobs, verbose)
    print(run([gcc_tool('gcc'), *cfg['cpu'], *cfg['ldflags'], '-Wl,-Map=build/firmware.map',
               *(o.as_posix() for o in objects), '-o', 'build/firmware.elf'], project, verbose), end='')
    run([gcc_tool('objcopy'), '-O', 'binary', 'build/firmware.elf', 'build/firmware.bin'], project, verbose)
    return (project / 'build/firmware.bin').read_bytes()


def stage0(verbose):
    boot, out = ROOT / 'boot', ROOT / 'boot/build'
    out.mkdir(exist_ok=True)
    run([gcc_tool('gcc'), '-march=rv32imac_zicsr_zifencei', '-mabi=ilp32', '-Os', '-Wall', '-ffreestanding', '-nostdlib',
         '-msmall-data-limit=0', '-Wl,--no-warn-rwx-segments', '-T', 'stage0.ld', 'stage0.c', '-o', 'build/stage0.elf'], boot, verbose)
    run([gcc_tool('objcopy'), '-O', 'binary', 'build/stage0.elf', 'build/stage0.bin'], boot, verbose)
    return (out / 'stage0.bin').read_bytes()


def image(code, version):
    """The application image (boot/image.h): header, code, trailer."""
    code += b'\xff' * (-len(code) % 4)      # stage-0 reads words
    major, minor, rev = (int(x) for x in version.split('.'))
    head = struct.pack('<IIHHIIBBHIII24x', MAGIC, 0, HDR, 0, len(code), 0, major, minor, rev, 0, 0, PRODUCT)
    body = head + struct.pack('<I', zlib.crc32(head + code)) + code
    sha = struct.pack('<HH', 0x10, 32) + hashlib.sha256(body).digest()
    return body + struct.pack('<HH', 0x6907, 4 + len(sha)) + sha


def version_of(project):
    """The version in project.toml; None: not an application (the DFU app)."""
    path = project / 'project.toml'
    return tomllib.loads(path.read_text(encoding='utf-8')).get('version') if path.exists() else None


def main():
    ap = argparse.ArgumentParser(formatter_class=argparse.RawDescriptionHelpFormatter, description=__doc__)
    ap.add_argument('project', nargs='*', type=Path, help='a folder with a project.toml')
    ap.add_argument('--version', help="instead of the version in project.toml")
    ap.add_argument('--clean', action='store_true', help='compile everything again')
    ap.add_argument('-j', '--jobs', type=int, default=os.cpu_count())
    ap.add_argument('-v', '--verbose', action='store_true', help='print the commands')
    a = ap.parse_args()

    try:
        import yaml     # noqa: F401  (gen_syscfg.py)
    except ImportError:
        sys.exit('PyYAML is missing: python3 -m pip install -r requirements.txt')

    projects = [p.resolve() if p.exists() else ROOT / p for p in a.project] or \
        sorted(p.parent for p in ROOT.glob('*/project.toml') if version_of(p.parent))
    for p in projects:
        if version_of(p) is None:
            sys.exit(f'{p.name}: no application (no project.toml with a version)')
    dfu_app = ROOT / 'dfu_app'
    if a.clean:
        for p in (dfu_app, *projects):
            shutil.rmtree(p / 'build', ignore_errors=True)

    boot, dfu = stage0(a.verbose), build(dfu_app, a.jobs, a.verbose)    # the linker checks the sizes (Link.ld)
    for p in projects:
        img = image(build(p, a.jobs, a.verbose), a.version or version_of(p))
        out = p / 'build'
        (out / 'update.img').write_bytes(img)
        (out / 'full_flash.bin').write_bytes((boot.ljust(APP, b'\xff') + img).ljust(DFU, b'\xff') + dfu)
        run([gcc_tool('objcopy'), '-I', 'binary', '-O', 'ihex', out / 'full_flash.bin', out / 'full_flash.hex'], ROOT, a.verbose)
        print(f'{p.name}/build: update.img ({len(img)} B of the {DFU - APP} B slot), full_flash.bin, full_flash.hex\n')


if __name__ == '__main__':
    main()
