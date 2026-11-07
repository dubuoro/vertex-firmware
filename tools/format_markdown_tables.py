"""Align the pipe tables in markdown files.

The markdown lint (`.pymarkdown.json`, rule md060) requires every column of a table to be
padded to the same width, which is tedious and error-prone by hand and the first thing to
break when a cell is edited. This rewrites the tables; the lint then only has to confirm.

    python tools/format_markdown_tables.py            # rewrite docs/, README.md, CLAUDE.md
    python tools/format_markdown_tables.py --check    # list files that would change, exit 1
    python tools/format_markdown_tables.py FILE...    # rewrite only these

Only the padding changes. Cell text, a file's line endings and fenced code blocks are left
as they are. A pipe inside a backtick span is part of the cell, not a column separator.
"""

import sys
import unicodedata
from pathlib import Path

from _common import REPO_ROOT

CANDIDATES = ("docs", "README.md", "CLAUDE.md")

MIN_WIDTH = 3  # a delimiter cell needs at least `---`


def display_width(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in "WF" else 1 for ch in text)


def split_row(line: str):
    """The cells of one table row, stripped, honouring backtick spans."""
    cells, current, in_code = [], "", False
    for ch in line.strip()[1:-1]:
        if ch == "`":
            in_code = not in_code
        if ch == "|" and not in_code:
            cells.append(current.strip())
            current = ""
        else:
            current += ch
    cells.append(current.strip())
    return cells


def format_table(lines):
    """Aligned copy of a table given as its lines (header, delimiter, rows)."""
    rows = [split_row(line) for line in lines]
    columns = len(rows[0])
    # A ragged row is a content error (md056). Leave it for the lint to report.
    if any(len(row) != columns for row in rows) or len(rows) < 2:
        return list(lines)

    widths = [
        max([MIN_WIDTH] + [display_width(row[i]) for index, row in enumerate(rows) if index != 1])
        for i in range(columns)
    ]
    formatted = []
    for index, row in enumerate(rows):
        if index == 1:
            cells = ["-" * widths[i] for i in range(columns)]
        else:
            cells = [row[i] + " " * (widths[i] - display_width(row[i])) for i in range(columns)]
        formatted.append("| " + " | ".join(cells) + " |")
    return formatted


def format_text(text: str) -> str:
    """`text` with every table outside a fenced code block aligned."""
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.split(newline)
    result, index, fence = [], 0, None

    while index < len(lines):
        line = lines[index]
        stripped = line.lstrip()

        if stripped.startswith(("```", "~~~")):
            marker = stripped[:3]
            fence = None if fence == marker else (fence or marker)
            result.append(line)
            index += 1
        elif fence is None and line.startswith("|") and line.rstrip().endswith("|"):
            end = index
            while end < len(lines) and lines[end].startswith("|") and lines[end].rstrip().endswith("|"):
                end += 1
            result.extend(format_table(lines[index:end]))
            index = end
        else:
            result.append(line)
            index += 1

    return newline.join(result)


def default_files():
    for name in CANDIDATES:
        path = REPO_ROOT / name
        if path.is_dir():
            yield from sorted(path.rglob("*.md"))
        elif path.is_file():
            yield path


def main(argv) -> int:
    check = "--check" in argv
    named = [Path(arg) for arg in argv if not arg.startswith("--")]
    changed = []

    for path in named or default_files():
        # newline="" keeps CRLF/LF exactly as the file has it.
        with open(path, encoding="utf-8", newline="") as handle:
            original = handle.read()
        formatted = format_text(original)
        if formatted != original:
            changed.append(path)
            if not check:
                with open(path, "w", encoding="utf-8", newline="") as handle:
                    handle.write(formatted)

    for path in changed:
        print(("would change " if check else "formatted ") + str(path))
    return 1 if check and changed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
