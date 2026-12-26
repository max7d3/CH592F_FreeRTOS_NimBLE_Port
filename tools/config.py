"""The tools' paths from config.toml (config.example.toml), for the other scripts."""
import shutil
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def load():
    path = ROOT / 'config.toml'
    try:
        return tomllib.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
    except tomllib.TOMLDecodeError as e:
        sys.exit(f'{path}: {e}')


CONFIG = load()


def get(section, key, default=''):
    return CONFIG.get(section, {}).get(key) or default


def program(path, setting):
    """The full path of a program, given as a path or as a name on the PATH."""
    found = shutil.which(str(Path(path).expanduser()))
    if found is None:
        sys.exit(f'{path} not found. Set {setting} in config.toml (copy config.example.toml).')
    return found


def gcc_tool(name):
    tool = get('toolchain', 'prefix', 'riscv32-wch-elf-') + name
    folder = get('toolchain', 'dir')
    return program(Path(folder) / tool if folder else tool, '[toolchain] dir')
