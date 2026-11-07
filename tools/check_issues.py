"""Optional online check: every issue a marker references exists and is still open.

check_markers.py proves the shape (`(#123)`); this proves the issue. A marker pointing at a
closed issue is code that says work remains after the work was declared done, and a number
that was never issued is a marker nobody can follow. Both are caught here.

Needs the network and the GitHub CLI (`gh auth login`), which is why it is not part of
check_all.py. Run it by hand before a release, or as its own scheduled CI job:

    python tools/check_issues.py

Exit codes: 0 all references resolve to open issues, 1 a reference does not, 2 the check
could not run (no `gh`, not logged in, offline). A check that cannot run says so; it does
not pass.
"""

import json
import re
import shutil
import subprocess
import sys

from _common import iter_files, read_lines, relative, report
from check_markers import MARKER_RE, SCANNED_SUFFIXES

REFERENCE_RE = re.compile(r"^#(\d+)$")


def referenced_issues():
    """Map issue number to the 'file:line' places that cite it."""
    found = {}
    for path in iter_files(SCANNED_SUFFIXES):
        rel = relative(path)
        for number, line in enumerate(read_lines(path), start=1):
            for match in MARKER_RE.finditer(line):
                reference = match.group(2)
                ref = REFERENCE_RE.match(reference) if reference else None
                if ref:
                    found.setdefault(int(ref.group(1)), []).append(f"{rel}:{number}")
    return found


def issue_state(gh: str, number: int):
    """'OPEN', 'CLOSED', or None when the issue does not exist."""
    result = subprocess.run(
        [gh, "issue", "view", str(number), "--json", "state"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        if "Could not resolve" in result.stderr or "not found" in result.stderr.lower():
            return None
        raise RuntimeError(result.stderr.strip() or "gh issue view failed")
    return json.loads(result.stdout)["state"]


def main() -> int:
    gh = shutil.which("gh")
    if gh is None:
        print("issues: the GitHub CLI (gh) is not installed; cannot check")
        return 2

    references = referenced_issues()
    if not references:
        print("issues: OK (no markers reference an issue)")
        return 0

    failures = []
    try:
        for number in sorted(references):
            state = issue_state(gh, number)
            places = ", ".join(references[number])
            if state is None:
                failures.append(f"#{number} does not exist (cited at {places})")
            elif state != "OPEN":
                failures.append(f"#{number} is {state.lower()} but still cited at {places}")
    except RuntimeError as error:
        print(f"issues: could not query GitHub: {error}")
        return 2

    return report("issues", failures)


if __name__ == "__main__":
    sys.exit(main())
