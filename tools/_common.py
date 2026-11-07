"""Shared helpers for the tools/ checks.

Each check is runnable on its own; this only holds what more than one of them needs.
"""

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

# Directories that hold hand-written source. Anything outside these is not ours.
SOURCE_DIRS = ("include", "src", "main", "sim", "test", "tools")

CXX_SUFFIXES = (".cpp", ".hpp", ".c", ".h", ".cc", ".cxx")

# Build output, dependencies, and caches.
EXCLUDED_PARTS = (".pio", ".git", "node_modules", "__pycache__", ".venv", "venv", "dist")


def is_excluded(path: Path) -> bool:
    return any(part in EXCLUDED_PARTS for part in path.parts)


def iter_files(suffixes, dirs=SOURCE_DIRS):
    """Every source file with one of `suffixes` under `dirs`, in a stable order."""
    for directory in dirs:
        root = REPO_ROOT / directory
        if not root.is_dir():
            continue
        for path in sorted(root.rglob("*")):
            if path.is_file() and path.suffix in suffixes and not is_excluded(path):
                yield path


def iter_cxx_files():
    return iter_files(CXX_SUFFIXES)


def relative(path: Path) -> str:
    return path.relative_to(REPO_ROOT).as_posix()


def read_lines(path: Path):
    """Source lines, with a byte-order mark stripped if present.

    utf-8-sig rather than utf-8: an editor on Windows can leave a BOM, and it would
    otherwise sit in front of the first `#include` and hide it from a line-anchored
    pattern, so the check would pass by failing to look.
    """
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    return text.splitlines()


def report(check_name: str, failures) -> int:
    """Print failures and return the process exit code."""
    failures = list(failures)
    if not failures:
        print(f"{check_name}: OK")
        return 0
    print(f"{check_name}: {len(failures)} problem(s)")
    for failure in failures:
        print(f"  {failure}")
    return 1
