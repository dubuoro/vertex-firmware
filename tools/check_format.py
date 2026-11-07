"""Format check.

.clang-format at the repository root is authoritative; this only asks whether the tree
agrees with it. `InsertBraces` requires clang-format 15 or newer, so the version is
checked rather than assumed: an older binary would silently stop enforcing that rule.
"""

import re
import shutil
import subprocess
import sys

from _common import iter_cxx_files, report

MINIMUM_MAJOR = 15


def clang_format_major(binary: str) -> int:
    output = subprocess.run(
        [binary, "--version"], capture_output=True, text=True, check=True
    ).stdout
    for token in output.split():
        if token[0].isdigit():
            return int(token.split(".")[0])
    raise RuntimeError(f"cannot parse clang-format version from: {output.strip()}")


def main() -> int:
    binary = shutil.which("clang-format")
    if binary is None:
        print("format: clang-format not found; pip install -r requirements-dev.txt")
        return 1

    major = clang_format_major(binary)
    if major < MINIMUM_MAJOR:
        print(f"format: clang-format {major} is too old; InsertBraces needs {MINIMUM_MAJOR}+")
        return 1

    files = list(iter_cxx_files())
    if not files:
        print("format: OK (no source files)")
        return 0

    result = subprocess.run(
        [binary, "--dry-run", "--Werror", "--style=file", *[str(f) for f in files]],
        capture_output=True,
        text=True,
        check=False,
    )

    if result.returncode == 0:
        return report("format", [])

    # clang-format reports one diagnostic per deviation; collapse to one line per file.
    # The path is matched rather than split on ':', which would cut a Windows drive
    # letter off at "D".
    diagnostic = re.compile(r"^(.*?):\d+:\d+: (?:warning|error):")
    offenders = sorted(
        {match.group(1) for match in map(diagnostic.match, result.stderr.splitlines()) if match}
    )
    return report("format", [f"{path} needs reformatting" for path in offenders])


if __name__ == "__main__":
    sys.exit(main())
