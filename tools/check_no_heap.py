"""Check that the toolhead image links no heap allocator.

Non-negotiable 5: no heap after initialisation. The toolhead has none at all, so the linked
image is the place to prove it: any `malloc` or `operator new` in it was pulled in by some
call, ours or a library's (a stray `new`, `std::function`, a newlib `printf`). `<new>` is
allowed for placement new (check_layering.py), which this also tells apart from the real thing,
since placement new links no allocator. Run it after building the toolhead image:

    python tools/check_no_heap.py .pio/build/stm32g0/firmware.elf

CI runs it after building `stm32g0`. Exits 0 when none is linked, 1 when one is, 2 when it
cannot run. There is no equivalent for the ESP32-S3: ESP-IDF owns a heap and uses it itself.

Names are the raw (mangled) ones: `_Znw*` and `_Zna*` are the global `operator new` forms (plain,
array, nothrow, over-aligned), `_Zdl*` and `_Zda*` the deletes. Both defined and undefined symbols count, since either means a reference.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

from check_no_double import symbol_names

C_HEAP_SYMBOLS = frozenset(
    {
        "malloc", "calloc", "realloc", "free", "aligned_alloc", "memalign", "posix_memalign",
        "valloc", "pvalloc",
        "_malloc_r", "_calloc_r", "_realloc_r", "_free_r", "_memalign_r", "_valloc_r",
        "_pvalloc_r",
    }
)

# Every global operator new / delete: plain, array, nothrow, sized and over-aligned forms all
# start with these. A class-scope operator is `_ZN...` and does not match.
OPERATOR_RE = re.compile(r"^_Z(?:nw|na|dl|da)")

# Placement new takes the address of storage that already exists and allocates nothing; the
# project allows it (`<new>`, check_layering.py), and the matching delete is a no-op.
PLACEMENT = frozenset({"_ZnwjPv", "_ZnwmPv", "_ZnajPv", "_ZnamPv", "_ZdlPvS_", "_ZdaPvS_"})


def heap_symbols(names) -> list[str]:
    """The heap allocator symbols among `names`, sorted and without repeats."""
    return sorted({n for n in names if n in C_HEAP_SYMBOLS or (OPERATOR_RE.match(n) and n not in PLACEMENT)})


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

    found = heap_symbols(names)
    for name in found:
        print(f"HEAP  {name}")

    if found:
        print(f"\n{len(found)} heap symbols linked into the image")
        return 1

    print("no heap allocator is linked")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
