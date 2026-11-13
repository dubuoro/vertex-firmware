"""Check that the functions listed in `tools/iram_symbols.txt` really are in internal RAM.

Placement is expressed in two places that both fail quietly. A section attribute on a
function whose header was not included compiles fine and does nothing; a linker-fragment
entry whose archive member has been renamed by a toolchain upgrade is accepted by ldgen
and does nothing. Neither shows up as a warning.

So the address is read back out of the linked ELF, which is the only place the answer is
not a claim. Run it after building an ESP32-S3 image:

    python tools/check_iram.py .pio/build/<env>/firmware.elf

It is not part of check_all.py because it needs a built ELF and the Xtensa toolchain.
Exits 0 when every listed symbol is in IRAM, 1 when one is not, 2 when it cannot run.

The list of symbols is data, not code: edit `iram_symbols.txt`, one demangled name per
line, `#` for comments. Everything reachable per step buffer belongs on it; init-time code
does not, since it runs before the stream starts and costs nothing in flash. The list is
empty until the motion path exists, and an empty list is reported, not passed silently.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

# ESP32-S3 internal instruction RAM (TRM, hardware section on memory map). Code anywhere
# else is fetched through the flash cache, which is unavailable while flash is written.
# Re-check against the TRM revision in use before relying on these bounds.
IRAM_LOW = 0x40370000
IRAM_HIGH = 0x403E0000

SYMBOLS_FILE = Path(__file__).resolve().parent / "iram_symbols.txt"

TOOLCHAIN = Path.home() / ".platformio/packages/toolchain-xtensa-esp-elf/bin"


def find_nm() -> str:
    """The PlatformIO package's `nm`, else `xtensa-esp32s3-elf-nm` on PATH (Linux CI)."""
    suffix = ".exe" if sys.platform == "win32" else ""
    packaged = TOOLCHAIN / f"xtensa-esp32s3-elf-nm{suffix}"
    if packaged.exists():
        return str(packaged)
    return shutil.which("xtensa-esp32s3-elf-nm") or "xtensa-esp32s3-elf-nm"


def required_symbols(path: Path = SYMBOLS_FILE) -> list[str]:
    names = []
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            names.append(line)
    return names


def bare_name(full: str) -> str:
    """`full` without its trailing parameter list, so `(anonymous namespace)::f(int) const`
    becomes `(anonymous namespace)::f` and `A::operator()(int)` becomes `A::operator()`."""
    name = re.sub(r"(?:\s+(?:const|volatile|noexcept|&&|&))+$", "", full)
    if not name.endswith(")"):
        return name
    depth = 0
    for index in range(len(name) - 1, -1, -1):
        if name[index] == ")":
            depth += 1
        elif name[index] == "(":
            depth -= 1
            if depth == 0:
                return name[:index]
    return name


def parse_nm(text: str) -> dict[str, list[int]]:
    """Every address per name. Overloads share a stripped name, so one address would let an
    overload left in flash hide behind one in IRAM."""
    found: dict[str, list[int]] = {}
    for line in text.splitlines():
        match = re.match(r"^([0-9a-f]{8}) [TtWw] (.+)$", line)
        if match:
            address = int(match.group(1), 16)
            full = match.group(2)
            # Listed under both forms: a bare name covers every overload, a full signature
            # names one.
            for key in {full, bare_name(full)}:
                found.setdefault(key, []).append(address)
    return found


def symbols(elf: Path) -> dict[str, list[int]]:
    out = subprocess.run([find_nm(), "-C", str(elf)], capture_output=True, text=True, check=True)
    return parse_nm(out.stdout)


def misplaced(required: list[str], found: dict[str, list[int]]) -> list[str]:
    failures = []
    for name in required:
        addresses = found.get(name)
        if not addresses:
            failures.append(f"{name}: not in the image (renamed, or inlined away?)")
            continue
        for address in addresses:
            if not IRAM_LOW <= address < IRAM_HIGH:
                failures.append(f"{name}: at 0x{address:08x}, outside IRAM")
    return failures


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2

    elf = Path(sys.argv[1])
    if not elf.exists():
        print(f"no such ELF: {elf}")
        return 2

    if not SYMBOLS_FILE.exists():
        print(f"no {SYMBOLS_FILE.name}; nothing to check")
        return 2
    required = required_symbols()
    if not required:
        print(f"{SYMBOLS_FILE.name} lists no symbols; the check has nothing to prove")
        return 2

    try:
        found = symbols(elf)
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"cannot read symbols from the ELF: {error}")
        return 2

    failures = misplaced(required, found)
    for failure in failures:
        print(f"NOT IN IRAM  {failure}")

    if failures:
        print(f"\n{len(failures)} of {len(required)} symbols misplaced")
        return 1

    print(f"all {len(required)} listed symbols are in IRAM")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
