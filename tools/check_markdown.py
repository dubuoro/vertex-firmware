"""Markdown lint with pymarkdownlnt.

Runs `python -m pymarkdown` with the interpreter that is running this script, not a bare
`pymarkdown` from PATH: on a machine with several Pythons the bare name can resolve to one
that does not have the package, or to another program's bundled interpreter.

Rules are configured in `.pymarkdown.json` at the repository root. Fix a violation rather
than disabling its rule; a rule is turned off only in that file, with the reason in the
commit that does it.

Only files this repository owns are scanned. Dependency and build trees can hold `.md`
files that are not ours to fix, so they are never walked.
"""

import subprocess
import sys

from _common import REPO_ROOT, report

CONFIG = REPO_ROOT / ".pymarkdown.json"

# Explicit paths, not "." : see the module docstring. Missing ones are skipped so a fresh
# repository without `docs/` yet still passes.
CANDIDATES = ("docs", "README.md", "CLAUDE.md")


def main() -> int:
    targets = [name for name in CANDIDATES if (REPO_ROOT / name).exists()]
    if not targets:
        print("markdown: OK (no markdown to check)")
        return 0

    command = [sys.executable, "-m", "pymarkdown"]
    if CONFIG.is_file():
        command += ["--config", str(CONFIG)]
    command += ["scan", "--recurse", *targets]

    try:
        result = subprocess.run(
            command, cwd=REPO_ROOT, capture_output=True, text=True, check=False
        )
    except OSError as error:
        return report("markdown", [f"cannot run pymarkdown: {error}"])

    if "No module named pymarkdown" in result.stderr:
        return report("markdown", ["pymarkdownlnt not installed; pip install -r requirements-dev.txt"])

    # pymarkdown exits 1 for findings and 2 for a usage or configuration error. Both fail
    # the check, but only the first is a finding in a file.
    findings = [line for line in result.stdout.splitlines() if line.strip()]
    if result.returncode == 0:
        return report("markdown", [])
    if result.returncode == 1:
        return report("markdown", findings)
    return report("markdown", [f"pymarkdown failed to run (exit {result.returncode})"] +
                  [line for line in (result.stderr + result.stdout).splitlines() if line.strip()])


if __name__ == "__main__":
    sys.exit(main())
