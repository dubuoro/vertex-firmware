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
NM = TOOLCHAIN / "xtensa-esp32s3-elf-nm.exe"


def required_symbols(path: Path = SYMBOLS_FILE) -> list[str]:
    names = []
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            names.append(line)
    return names


def symbols(elf: Path) -> dict[str, int]:
    nm = NM if NM.exists() else Path("xtensa-esp32s3-elf-nm")
    out = subprocess.run([str(nm), "-C", str(elf)], capture_output=True, text=True, check=True)

    found: dict[str, int] = {}
    for line in out.stdout.splitlines():
        match = re.match(r"^([0-9a-f]{8}) [TtWw] (.+)$", line)
        if match:
            # Strip the argument list: the check names functions, not overloads.
            found[match.group(2).split("(")[0]] = int(match.group(1), 16)
    return found


def misplaced(required: list[str], found: dict[str, int]) -> list[str]:
    failures = []
    for name in required:
        address = found.get(name)
        if address is None:
            failures.append(f"{name}: not in the image (renamed, or inlined away?)")
        elif not IRAM_LOW <= address < IRAM_HIGH:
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
