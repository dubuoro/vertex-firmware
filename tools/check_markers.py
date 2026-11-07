"""Marker check: every work marker in the code names a GitHub issue.

A marker is one of the four type words, an issue reference in parentheses, then a colon:

    <TYPE>(#123): why this is here

Fails when a marker carries no issue number, or a number that is not of the form `#<digits>`.
It runs offline on purpose, so it can sit in `check_all.py` and in a pre-commit routine
without a network or a `gh` login. Whether the referenced issue exists and is still open is
`check_issues.py`, a separate optional job.

Requiring the colon keeps prose that merely mentions one of the words from being read as a
marker.

The type words are assembled from fragments rather than written literally, so this file
can be scanned like any other rather than excluded from the sweep and going unchecked.
No worked example with a real type word appears in this file for the same reason: it would
be a marker.
"""

import re
import sys

from _common import iter_files, read_lines, relative, report

MARKER_TYPES = ("TO" + "DO", "FIX" + "ME", "BU" + "G", "RESEAR" + "CH")

SCANNED_SUFFIXES = (".cpp", ".hpp", ".c", ".h", ".cc", ".cxx", ".py", ".ini", ".yml", ".yaml")

# Group 1 is the type word, group 2 the parenthesised reference if there is one.
MARKER_RE = re.compile(r"\b(" + "|".join(MARKER_TYPES) + r")\b(?:\(([^)]*)\))?\s*:")

ISSUE_REF_RE = re.compile(r"^#\d+$")


def marker_problems(line: str):
    """Problems with the markers on one line, as short messages without a location."""
    problems = []
    for match in MARKER_RE.finditer(line):
        word, reference = match.group(1), match.group(2)
        if reference is None:
            problems.append(f"{word} carries no issue number")
        elif not ISSUE_REF_RE.match(reference):
            problems.append(f"{word}({reference}) is not an issue reference like (#123)")
    return problems


def main() -> int:
    failures = []

    for path in iter_files(SCANNED_SUFFIXES):
        rel = relative(path)
        for number, line in enumerate(read_lines(path), start=1):
            for problem in marker_problems(line):
                failures.append(f"{rel}:{number}: {problem}")

    return report("markers", failures)


if __name__ == "__main__":
    sys.exit(main())
