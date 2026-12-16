"""Check that the toolhead application does not write the internal flash.

A write or erase of the flash of the STM32G0 suspends its only core, and with it the step
interrupt of the extruder, the heater loop and the receipt of an ESTOP. The application writes
none today: the update is the bootloader's. The first writer (the page of the toolhead
configuration, update §6) needs a gate that refuses the write while the extruder runs or the
heater is on, and the interrupts in RAM (#118). Until then the HAL write calls and the writes to
the flash controller registers are found here, at the source, so that one cannot arrive without it.

Scans `targets/stm32g0` and `lib/toolhead`. Comment and literal blanking is shared with
check_double_token.py (shortcut: a write through another name for the controller, such as a raw
`FLASH_BASE` address, is not found; none exist, and the gate of #118 replaces this check).
"""

import re
import sys

from _common import CXX_SUFFIXES, iter_files, read_lines, relative, report
from check_double_token import NOISE_RE, _blank

SCANNED_DIRS = ("targets/stm32g0", "lib/toolhead")
HAL_WRITE_RE = re.compile(r"(?<![\w])HAL_FLASH(?:Ex)?_(?:Program|Erase|Unlock|OB_Unlock)\w*")
REGISTER_RE = re.compile(r"(?<![\w])FLASH\s*->\s*(?:CR|KEYR|OPTKEYR)\b")


def flash_write_problems(lines):
    """`(line_number, message)` for each flash write in one file's lines."""
    code = NOISE_RE.sub(_blank, "\n".join(lines))
    found = []
    for number, line in enumerate(code.split("\n"), start=1):
        if HAL_WRITE_RE.search(line) or REGISTER_RE.search(line):
            found.append((number, "a flash write on the toolhead needs the gate of #118"))
    return found


def main() -> int:
    failures = []
    for path in iter_files(CXX_SUFFIXES, SCANNED_DIRS):
        rel = relative(path)
        for number, message in flash_write_problems(read_lines(path)):
            failures.append(f"{rel}:{number}: {message}")
    return report("toolhead-flash", failures)


if __name__ == "__main__":
    sys.exit(main())
