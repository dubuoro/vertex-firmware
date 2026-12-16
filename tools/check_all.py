"""Run every mechanical check. Non-zero if any of them fails.

Each check is also runnable on its own; this is what CI and the pre-commit routine call.
Run it with the interpreter that has requirements-dev.txt installed: on this PC `python` on
PATH can resolve to another program's bundled Python, so use `C:\\Python313\\python.exe`
or the project's venv.

check_issues.py is deliberately not in this list: it needs the network and a `gh` login, so
it runs as its own optional job.
"""

import subprocess
import sys
from pathlib import Path

CHECKS = (
    ("check_format.py",),
    ("check_layering.py",),
    ("check_libraries.py",),
    ("check_markers.py",),
    ("check_isr_safe.py",),
    ("check_double_token.py",),
    ("check_heap_token.py",),
    ("check_toolhead_flash.py",),
    ("check_markdown.py",),
    # pymarkdownlnt 0.9.41 lists md060 (table alignment) as enabled but never reports it,
    # so the formatter's --check is what enforces aligned tables. Re-test when upgrading.
    ("format_markdown_tables.py", "--check"),
    ("check_sdkconfig.py",),
)


def run(label: str, command) -> bool:
    # flush: the parent's stdout is block-buffered when piped, so without this the
    # headings arrive after the output they are meant to label.
    print(f"--- {label} " + "-" * max(4, 60 - len(label)), flush=True)
    return subprocess.run(command, check=False).returncode == 0


def main() -> int:
    here = Path(__file__).resolve().parent
    failed = []

    for script, *args in CHECKS:
        label = " ".join([script, *args])
        if not run(label, [sys.executable, str(here / script), *args]):
            failed.append(label)

    # The checks are code too; a regression in one is a silent hole in the gate.
    selftest = [
        sys.executable, "-m", "unittest", "discover",
        "-s", str(here / "tests"), "-t", str(here), "-p", "test_*.py",
    ]
    if not run("tools self-tests", selftest):
        failed.append("tools self-tests")

    print("-" * 64)
    if failed:
        print("FAILED: " + ", ".join(failed))
        return 1
    print("all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
