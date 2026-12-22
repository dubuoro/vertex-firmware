"""The identifier of a firmware build: a 32-bit hash of the sources that decide what runs.

The two boards compare it at the handshake and go on only if it is equal (ADR 0013, link §2).
It changes when the firmware changes and not when anything else does: documents, tests, the
checks in tools/, the spikes and the host target do not enter it, so a commit that touches only
those leaves the identifier and the boards already flashed with it are still a pair.

What enters: `lib/`, every `targets/` directory but `host/`, `platformio.ini`,
`sdkconfig.defaults`, and the two scripts that set the compiler flags of an image. A file is hashed
with its path and its content with line endings normalised, so a checkout on Windows and one on
Linux give the same value.

shortcut: the list below is by hand; a new place that changes the image (a linker script, a new
script that sets flags) must be added to it, or a change there will not move the identifier.
"""

import hashlib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

HASHED = (
    "lib",
    "targets",
    "platformio.ini",
    "sdkconfig.defaults",
    "tools/pio_language_subset.py",
    "tools/pio_warnings.py",
    "tools/pio_toolhead_image.py",
    "tools/toolhead_image.py",
)
NOT_HASHED_PARTS = ("host", "__pycache__")


def _files(root: Path):
    for entry in HASHED:
        path = root / entry
        if path.is_file():
            yield path
        elif path.is_dir():
            for found in sorted(path.rglob("*")):
                relative = found.relative_to(root)
                if found.is_file() and not any(part in NOT_HASHED_PARTS for part in relative.parts):
                    yield found


def build_id(root: Path = REPO_ROOT) -> int:
    """The identifier of the sources under `root`, never 0 (0 is the value of an unset one)."""
    digest = hashlib.sha256()
    for path in sorted(_files(root), key=lambda p: p.relative_to(root).as_posix()):
        digest.update(path.relative_to(root).as_posix().encode("utf-8"))
        digest.update(b"\0")
        digest.update(path.read_bytes().replace(b"\r\n", b"\n"))
        digest.update(b"\0")
    value = int.from_bytes(digest.digest()[:4], "little")
    return value or 1


if __name__ == "__main__":
    print(f"0x{build_id():08X}")
