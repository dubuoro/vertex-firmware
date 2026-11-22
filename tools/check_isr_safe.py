"""ISR-safe check: the interrupt-reachable marker and the RAM placement attribute go together.

conventions §6 puts interrupt-reachable code in RAM by a portable attribute and has it carry
a `// ISR-SAFE` comment. The two halves fail quietly and independently. A function with the
marker but without the attribute stays in flash, and faults or stalls the first time the flash
cache is off. A function with the attribute but without the marker is interrupt-reachable
code nobody reviews as such.

Fails when either half has no partner nearby: the marker needs the attribute on its own line or
within the next NEIGHBOUR_LINES non-blank lines (the declaration the comment sits on top of),
and the attribute needs the marker on its own line or within the previous NEIGHBOUR_LINES
non-blank lines. Blank lines do not count, so spacing cannot hide a pairing or fake one.

Only lib/ and targets/ are scanned: test code and tooling are not interrupt-reachable, and
excluding tools/ is also why literal examples of the marker are safe in this file, where
check_markers.py has to assemble its keywords from fragments.
"""

import re
import sys

from _common import CXX_SUFFIXES, iter_files, read_lines, relative, report

# One name in one place: the portable attribute does not exist in the code yet, and another
# name may be chosen.
PLACEMENT_MACRO = "VERTEX_RAM_CODE"

SCANNED_DIRS = ("lib", "targets")

NEIGHBOUR_LINES = 3

# `//`, optional spaces, the word, then nothing or a colon and free text. Requiring it straight
# after the slashes keeps prose such as "// see the ISR-SAFE rule" from counting as a marker.
MARKER_RE = re.compile(r"//\s*ISR-SAFE(?:\s*:.*)?\s*$")

# Whole word only: an identifier that merely contains the name (MY_..._X) is not a use.
MACRO_RE = re.compile(r"\b" + re.escape(PLACEMENT_MACRO) + r"\b")

# Defining, undefining or testing the macro is not placing code with it. Without this the one
# header that defines it would demand a marker beside the definition.
DIRECTIVE_RE = re.compile(r"^\s*#\s*(?:define|undef|ifdef|ifndef|if|elif)\b")


def is_use(line: str) -> bool:
    return bool(MACRO_RE.search(line)) and not DIRECTIVE_RE.match(line)


def is_marker(line: str) -> bool:
    return bool(MARKER_RE.search(line))


def _paired(lines, index: int, predicate, step: int) -> bool:
    """True when `predicate` holds on this line or on the next/previous few non-blank ones."""
    if predicate(lines[index]):
        return True
    seen = 0
    position = index + step
    while 0 <= position < len(lines) and seen < NEIGHBOUR_LINES:
        if lines[position].strip():
            seen += 1
            if predicate(lines[position]):
                return True
        position += step
    return False


def isr_safe_problems(lines):
    """`(line_number, message)` for each unpaired marker or attribute in one file's lines."""
    problems = []
    for index, line in enumerate(lines):
        if is_marker(line) and not _paired(lines, index, is_use, +1):
            problems.append(
                (index + 1, f"ISR-SAFE marker without {PLACEMENT_MACRO} on the declaration")
            )
        if is_use(line) and not _paired(lines, index, is_marker, -1):
            problems.append((index + 1, f"{PLACEMENT_MACRO} without an ISR-SAFE marker above"))
    return problems


def main() -> int:
    failures = []

    for path in iter_files(CXX_SUFFIXES, SCANNED_DIRS):
        rel = relative(path)
        for number, message in isr_safe_problems(read_lines(path)):
            failures.append(f"{rel}:{number}: {message}")

    return report("isr-safe", failures)


if __name__ == "__main__":
    sys.exit(main())
