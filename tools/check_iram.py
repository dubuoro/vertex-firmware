"""Check that the functions listed in `tools/iram_symbols.txt` really are in internal RAM.

Placement is expressed in two places that both fail quietly. A section attribute on a
function whose header was not included compiles fine and does nothing; a linker-fragment
entry whose archive member has been renamed by a toolchain upgrade is accepted by ldgen
and does nothing. Neither shows up as a warning.

So the address is read back out of the linked ELF, which is the only place the answer is
not a claim. Run it after building an ESP32-S3 image:

    python tools/check_iram.py .pio/build/<env>/firmware.elf [symbols-file]

The symbols file defaults to `iram_symbols.txt`; a spike passes its own list.

It is not part of check_all.py because it needs a built ELF and the Xtensa toolchain.
Exits 0 when every listed symbol is in IRAM, 1 when one is not, 2 when it cannot run.

Placement of the listed functions is not enough: the compiler adds data of its own (a `const`
table, a `switch` jump table, a string) in `.rodata`, which lives in flash, and PSRAM data is
as unreachable as flash while the cache is off (#38). So the check also walks the call tree
from each listed function and reports, for every IRAM function reached, a literal that points
into the external data window and a call to a function in flash. Indirect calls cannot be
followed and are not reported; neither are reads through a pointer the function was given.

The list of symbols is data, not code: edit `iram_symbols.txt`, one demangled name per
line, `#` for comments. Everything reachable per step buffer belongs on it; init-time code
does not, since it runs before the stream starts and costs nothing in flash. An empty list is
reported, not passed silently.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

from _common import find_nm

# ESP32-S3 internal instruction RAM (TRM, hardware section on memory map). Code anywhere
# else is fetched through the flash cache, which is unavailable while flash is written.
# Re-check against the TRM revision in use before relying on these bounds.
IRAM_LOW = 0x40370000
IRAM_HIGH = 0x403E0000

# Data reached through the cache, flash `.rodata` and PSRAM alike (0x3c000000 to 0x3dffffff).
DROM_LOW = 0x3C000000
DROM_HIGH = 0x3E000000  # 0x3dffffff itself is a mask constant, not a pointer

# IRAM functions known to name flash strings only on a path that is an assert failure (#38), or,
# for `twai_node_receive_from_isr`, on the three argument checks of IDF 6.0.1 (a null node or
# frame, a buffer in PSRAM, a node not enabled), each of which only logs and returns an error. The
# receive callback of the CAN driver (#120) passes a valid node and a buffer on the stack, so none
# of them is taken. `mmu_psram_check_ptr_addr_in_xip_psram_rodata_region`, linked with the constants in
# PSRAM (ADR 0038), compares a pointer with the two ends of that region and reads neither. The exemption is by function: re-read the disassembly after an IDF upgrade.
ALLOWED_FLASH_DATA = {
    "vPortExitCritical",
    "xPortEnterCriticalTimeout",
    "twai_node_receive_from_isr",
    "mmu_psram_check_ptr_addr_in_xip_psram_rodata_region",
}

SYMBOLS_FILE = Path(__file__).resolve().parent / "iram_symbols.txt"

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


def parse_functions(text: str) -> dict[str, int]:
    """Full demangled name to address, from `nm -C`."""
    found = {}
    for line in text.splitlines():
        match = re.match(r"^([0-9a-f]{8}) [TtWw] (.+)$", line)
        if match:
            found[match.group(2)] = int(match.group(1), 16)
    return found


def flash_data_reads(disassembly: str) -> list[str]:
    """Literals loaded by `l32r` that point into the cached data window: `0x3c0288fc STEP_PINS`."""
    reads = set()
    for line in disassembly.splitlines():
        # A template name holds `>` of its own: the annotation ends at the last one.
        match = re.search(r"l32r\s+\w+,\s+[0-9a-f]+ <.*> \(([0-9a-f]{8}) <(.*)>\)", line)
        if match and DROM_LOW <= int(match.group(1), 16) < DROM_HIGH and match.group(1) != "3dffffff":
            reads.add(f"0x{match.group(1)} {match.group(2)}")
    return sorted(reads)


def call_targets(disassembly: str, entries: set[int] | None = None) -> set[str]:
    """The names called. With `entries`, only the calls to one of those addresses."""
    targets = set()
    for line in disassembly.splitlines():
        match = re.search(r"call(?:0|4|8|12)\s+([0-9a-f]+) <(.*)>", line)
        if match and (entries is None or int(match.group(1), 16) in entries):
            targets.add(re.sub(r"\+0x[0-9a-f]+$", "", match.group(2)))
    return targets


def lost_targets(disassembly: str, low: int, high: int) -> set[int]:
    """Branch targets inside `[low, high)` that were not decoded as an instruction. A linear
    decode reads across the padding after a jump and swallows what follows."""
    decoded = {int(a, 16) for a in re.findall(r"^([0-9a-f]{8}):", disassembly, re.M)}
    branch = r"^[0-9a-f]{8}:\s+(?:b\w*|j|loop\w*)(?:\.n)?\s.*?\b([0-9a-f]{8}) <"
    targets = {int(a, 16) for a in re.findall(branch, disassembly, re.M)}
    return {t for t in targets - decoded if low <= t < high}


def whole_disassembly(dump, low: int, high: int) -> str:
    """`dump(low, high)` and, appended, the decode from every branch target it missed."""
    text = dump(low, high)
    tried: set[int] = set()
    while missing := lost_targets(text, low, high) - tried:
        target = min(missing)
        tried.add(target)
        text += dump(target, high)
    return text


def in_iram(address: int) -> bool:
    return IRAM_LOW <= address < IRAM_HIGH


def reachable_problems(roots: list[str], functions: dict[str, int], disassemble) -> list[str]:
    """Walk the call tree from `roots` (names as the listed symbols give them) through functions
    in IRAM. `disassemble(name)` returns the objdump text of one function."""
    problems = []
    seen = set()
    by_bare: dict[str, list[str]] = {}
    for full in functions:
        by_bare.setdefault(bare_name(full), []).append(full)
    pending = [full for root in roots for full in (by_bare.get(root, []) + ([root] if root in functions else []))]
    # A call goes to the start of a function. One into the middle of a symbol is padding decoded as
    # an instruction, which the decode from the branch target adds to and does not take away.
    entries = set(functions.values())
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        if not in_iram(functions[name]):
            continue  # a root in flash is reported by `misplaced`
        text = disassemble(name)
        if bare_name(name) not in ALLOWED_FLASH_DATA:
            for read in flash_data_reads(text):
                problems.append(f"{name}: reads {read} in flash or PSRAM data")
        for callee in sorted(call_targets(text, entries)):
            if callee not in functions:
                continue
            if functions[callee] >= 0x42000000:
                problems.append(f"{name}: calls {callee}, which is in flash")
            elif in_iram(functions[callee]):
                pending.append(callee)
    return problems


def find_tool(suffix: str) -> str:
    name = f"xtensa-esp32s3-elf-{suffix}" + (".exe" if sys.platform == "win32" else "")
    # The tool of this chip: the generic Xtensa one loses instructions after padding bytes.
    packaged = Path.home() / ".platformio/packages/toolchain-xtensa-esp-elf/bin" / name
    return str(packaged) if packaged.exists() else (shutil.which(name) or name)


def disassembler(elf: Path, functions: dict[str, int]):
    addresses = sorted(set(functions.values()))
    objdump = find_tool("objdump")

    def dump(low: int, high: int) -> str:
        out = subprocess.run([objdump, "-d", "-C", "--no-show-raw-insn", f"--start-address={low}", f"--stop-address={high}", str(elf)], capture_output=True, text=True, check=True)
        return out.stdout

    def run(name: str) -> str:
        low = functions[name]
        index = addresses.index(low)
        high = addresses[index + 1] if index + 1 < len(addresses) else low + 0x400
        return whole_disassembly(dump, low, high)

    return run


def symbols(elf: Path) -> dict[str, list[int]]:
    out = subprocess.run([find_nm("toolchain-xtensa-esp-elf", "xtensa-esp32s3-elf"), "-C", str(elf)], capture_output=True, text=True, check=True)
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
    if len(sys.argv) not in (2, 3):
        print(__doc__)
        return 2

    elf = Path(sys.argv[1])
    if not elf.exists():
        print(f"no such ELF: {elf}")
        return 2

    symbols_file = Path(sys.argv[2]) if len(sys.argv) == 3 else SYMBOLS_FILE
    if not symbols_file.exists():
        print(f"no {symbols_file.name}; nothing to check")
        return 2
    required = required_symbols(symbols_file)
    if not required:
        print(f"{symbols_file.name} lists no symbols; the check has nothing to prove")
        return 2

    try:
        found = symbols(elf)
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"cannot read symbols from the ELF: {error}")
        return 2

    failures = misplaced(required, found)
    try:
        nm = subprocess.run([find_nm("toolchain-xtensa-esp-elf", "xtensa-esp32s3-elf"), "-C", str(elf)], capture_output=True, text=True, check=True)
        functions = parse_functions(nm.stdout)
        failures += reachable_problems(required, functions, disassembler(elf, functions))
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"cannot read the call tree from the ELF: {error}")
        return 2
    for failure in failures:
        print(f"PROBLEM  {failure}")

    if failures:
        print(f"\n{len(failures)} problem(s) in {len(required)} listed symbols")
        return 1

    print(f"all {len(required)} listed symbols are in IRAM and read no flash data")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
