"""Check that the toolhead image links no double-precision soft-float routine.

The STM32G0 is a Cortex-M0+ with no FPU, so every `double` operation is a call into libgcc,
slow and large, and the project forbids the type. `-Wdouble-promotion` catches an implicit
promotion but not an explicit `double`, nor a libm call whose signature takes one. The linked
image is the only place where the answer is a fact rather than a claim, and a single `double`
operation pulls in a libgcc routine by name. Run it after building the toolhead image:

    python tools/check_no_double.py .pio/build/stm32g0/firmware.elf

It is not part of check_all.py because it needs a built ELF and the ARM toolchain; CI runs it
after building the `stm32g0` environment. Exits 0 when none is linked, 1 when one is, 2 when it
cannot run.

There is no equivalent for the ESP32-S3 image: ESP-IDF and its newlib link double-precision
routines of their own (the printf family among others), so their presence in that image says
nothing about project code. The check is toolhead-only for that reason.

The routines are data, not code: exact names in `DOUBLE_ROUTINES`, the comparison families in
`DOUBLE_FAMILY`. Single-precision helpers (`__aeabi_fadd`, `__addsf3`) and 64-bit integer ones
(`__aeabi_lmul`, `__aeabi_uldivmod`) do not match and are not flagged.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

# ARM EABI helpers and the generic libgcc names behind them. The conversions are listed in both
# directions: `__aeabi_f2d` is what a float passed to a variadic function pulls in.
DOUBLE_ROUTINES = (
    "__aeabi_dadd",
    "__aeabi_dsub",
    "__aeabi_drsub",
    "__aeabi_dmul",
    "__aeabi_ddiv",
    "__aeabi_d2f",
    "__aeabi_f2d",
    "__aeabi_d2iz",
    "__aeabi_d2uiz",
    "__aeabi_d2lz",
    "__aeabi_d2ulz",
    "__aeabi_i2d",
    "__aeabi_ui2d",
    "__aeabi_l2d",
    "__aeabi_ul2d",
    "__adddf3",
    "__subdf3",
    "__muldf3",
    "__divdf3",
    "__extendsfdf2",
    "__truncdfsf2",
    "__fixdfsi",
    "__fixunsdfsi",
    "__fixdfdi",
    "__fixunsdfdi",
    "__floatsidf",
    "__floatunsidf",
    "__floatdidf",
    "__floatundidf",
)

# Comparison families: `__aeabi_dcmpeq`, `__aeabi_cdcmple`, `__aeabi_cdrcmple` and the generic
# `__eqdf2`, `__ltdf2`, `__gtdf2`, `__unorddf2`, `__negdf2` and so on.
DOUBLE_FAMILY = re.compile(r"^(__aeabi_dcmp\w+|__aeabi_c(?:d|dr)cmp\w+|__\w+df2)$")

TOOLCHAIN = Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin"


def double_routines(names) -> list[str]:
    """The double-precision routines among `names`, sorted and without repeats."""
    exact = set(DOUBLE_ROUTINES)
    return sorted({name for name in names if name in exact or DOUBLE_FAMILY.match(name)})


def find_nm() -> str:
    """The PlatformIO package's `nm`, else `arm-none-eabi-nm` on PATH."""
    suffix = ".exe" if sys.platform == "win32" else ""
    packaged = TOOLCHAIN / f"arm-none-eabi-nm{suffix}"
    if packaged.exists():
        return str(packaged)
    return shutil.which("arm-none-eabi-nm") or "arm-none-eabi-nm"


def symbol_names(elf: Path) -> list[str]:
    out = subprocess.run([find_nm(), str(elf)], capture_output=True, text=True, check=True)
    names = []
    for line in out.stdout.splitlines():
        # "<address> <type> <name>", or "<type> <name>" for an undefined symbol.
        parts = line.split()
        if len(parts) >= 2:
            names.append(parts[-1])
    return names


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2

    elf = Path(sys.argv[1])
    if not elf.exists():
        print(f"no such ELF: {elf}")
        return 2

    try:
        names = symbol_names(elf)
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"cannot read symbols from the ELF: {error}")
        return 2

    found = double_routines(names)
    for name in found:
        print(f"DOUBLE  {name}")

    if found:
        print(f"\n{len(found)} double-precision routines linked into the image")
        return 1

    print("no double-precision routine is linked")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
