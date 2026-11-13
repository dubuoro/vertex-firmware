"""Check that the token `double` appears in no source under lib/ or targets/.

Non-negotiable 4 forbids `double`. `-Wdouble-promotion` catches implicit promotions only, and
check_no_double.py reads the toolhead ELF only, because ESP-IDF links double routines of its
own. An explicit `double` in motion, gcode, storage, app or web would pass both, so the source
is read directly.

Comments and string/character literals are blanked first, so prose and messages may say the
word. Raw string literals are not understood (shortcut: none exist in lib/ or targets/; handle
R"(...)" if one is added).
"""

import re
import sys

from _common import CXX_SUFFIXES, iter_files, read_lines, relative, report

SCANNED_DIRS = ("lib", "targets")

# Alternation order matters: a `//` inside a string is text, not a comment. A quote after a
# letter or digit is a C++14 digit separator (1'000) or an encoding prefix (L'a'), not the start
# of a char literal; leaving the latter unblanked is harmless, only `double` matters here.
NOISE_RE = re.compile(
    r"//[^\n]*|/\*.*?\*/|\"(?:\\.|[^\"\\\n])*\"|(?<![0-9A-Za-z_])'(?:\\.|[^'\\\n])*'",
    re.DOTALL,
)
DOUBLE_RE = re.compile(r"\bdouble\b")


def _blank(match) -> str:
    # Keep the newlines so reported line numbers stay true.
    return "\n" * match.group(0).count("\n")


def double_problems(lines):
    """`(line_number, message)` for each `double` in code, one file's lines."""
    code = NOISE_RE.sub(_blank, "\n".join(lines))
    return [
        (number, "`double` is forbidden; use float")
        for number, line in enumerate(code.split("\n"), start=1)
        if DOUBLE_RE.search(line)
    ]


def main() -> int:
    failures = []
    for path in iter_files(CXX_SUFFIXES, SCANNED_DIRS):
        rel = relative(path)
        for number, message in double_problems(read_lines(path)):
            failures.append(f"{rel}:{number}: {message}")
    return report("double-token", failures)


if __name__ == "__main__":
    sys.exit(main())
