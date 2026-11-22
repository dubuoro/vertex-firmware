"""Check that no source under lib/ or targets/ allocates from the heap by name.

Non-negotiable 5 forbids heap after initialisation. check_no_heap.py reads the toolhead ELF
only, and the host trap in test/heap_trap.hpp sees only what a test runs. A `new`, `delete` or
`malloc` family call in lib/ or targets/ is found here at the source. Placement new
(`new (storage) T`) allocates nothing and passes; `new (std::nothrow) T` does allocate and does
not. `= delete` and `operator new` declarations are not allocations. A composition root that may
allocate at startup (conventions §2) marks the line `// heap-init: <why>`.

Comment and literal blanking is shared with check_double_token.py (shortcut: raw string literals
are not understood, none exist in lib/ or targets/).
"""

import re
import sys

from _common import CXX_SUFFIXES, iter_files, read_lines, relative, report
from check_double_token import NOISE_RE, _blank

SCANNED_DIRS = ("lib", "targets")
C_HEAP_RE = re.compile(r"\b(?:malloc|calloc|realloc|free|aligned_alloc|posix_memalign)\s*\(")
NEW_RE = re.compile(r"\bnew\b")
DELETE_RE = re.compile(r"\bdelete\b")
HEAP_INIT = "heap-init:"


def _before(line: str, match) -> str:
    return line[: match.start()].rstrip()


def _allocating_new(line: str, match) -> bool:
    if _before(line, match).endswith("operator"):
        return False
    after = line[match.end() :].lstrip()
    if after.startswith("("):
        return after.startswith("(std::nothrow")
    return True


def heap_problems(lines):
    """`(line_number, message)` for each heap use in one file's lines."""
    code = NOISE_RE.sub(_blank, "\n".join(lines))
    found = []
    for number, line in enumerate(code.split("\n"), start=1):
        if HEAP_INIT in lines[number - 1]:
            continue
        if C_HEAP_RE.search(line):
            found.append((number, "a C heap call is forbidden after initialisation"))
        if any(_allocating_new(line, m) for m in NEW_RE.finditer(line)):
            found.append((number, "`new` allocates; placement new is the allowed form"))
        if any(
            not _before(line, m).endswith(("=", "operator")) for m in DELETE_RE.finditer(line)
        ):
            found.append((number, "`delete` implies a heap allocation"))
    return found


def main() -> int:
    failures = []
    for path in iter_files(CXX_SUFFIXES, SCANNED_DIRS):
        rel = relative(path)
        for number, message in heap_problems(read_lines(path)):
            failures.append(f"{rel}:{number}: {message}")
    return report("heap-token", failures)


if __name__ == "__main__":
    sys.exit(main())
