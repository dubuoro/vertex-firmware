"""Library check: lib/ holds exactly the layers of the table, each configured the same way.

Each layer is a PlatformIO library whose `library.json` carries the strict warning flags for
its code (conventions section 9): `tools/pio_warnings.py` reaches only `targets/`, so a layer
that loses its flags is compiled without `-Wdouble-promotion` and says nothing. The same list
sits in every file, so this makes drift between them a failure instead of a surprise.

The layers are the keys of `check_layering.LAYER_RANKS`; a directory in `lib/` that is not one,
or a layer without a directory, is reported. The `-std` is `c++17` and not `gnu++17` because
ESP-IDF appends its own `-std` after the project's, and a distinct spelling is the one that
survives the build's de-duplication (ADR 0001).
"""

import json
import re
import sys

from _common import REPO_ROOT, report
from check_layering import LAYER_RANKS

LIB_DIR = REPO_ROOT / "lib"
CMAKE_FILE = REPO_ROOT / "targets" / "CMakeLists.txt"

LAYER_FLAGS = [
    "-std=c++17",
    "-Wall",
    "-Wextra",
    "-Wshadow",
    "-Wdouble-promotion",
    "-Wconversion",
    "-Wsign-conversion",
    "-Wnon-virtual-dtor",
    "-Werror",
]


def directory_problems(found: set):
    """Mismatches between the directories in lib/ and the layers of the table."""
    problems = []
    for name in sorted(found - set(LAYER_RANKS)):
        problems.append(f"lib/{name}/ is not a layer in LAYER_RANKS")
    for name in sorted(set(LAYER_RANKS) - found):
        problems.append(f"layer '{name}' has no lib/{name}/")
    return problems


def library_problems(layer: str, data: dict):
    """Problems with one parsed `library.json`."""
    problems = []
    if data.get("name") != layer:
        problems.append(f"lib/{layer}/library.json: name is {data.get('name')!r}, expected {layer!r}")
    flags = data.get("build", {}).get("flags")
    if flags != LAYER_FLAGS:
        problems.append(f"lib/{layer}/library.json: build.flags differ from LAYER_FLAGS")
    return problems


def cmake_problems(text: str):
    """Warning flags of the esp32s3 target's CMake that differ from the layers' `-W` flags.

    ESP-IDF ignores `library.json` for the target itself, so its list is spelled in CMake and
    would drift silently. Only `-W` flags are compared: `-std` is spelled differently on purpose.
    """
    wanted = {flag for flag in LAYER_FLAGS if flag.startswith("-W")}
    # Comments are dropped, and so are -Wl, -Wa, -Wp: those pass options to other tools.
    code = re.sub(r"#[^\n]*", "", text)
    found = set(re.findall(r"-W(?![lap],)[\w-]+", code))
    return [f"targets/CMakeLists.txt: missing {flag}" for flag in sorted(wanted - found)] + [
        f"targets/CMakeLists.txt: {flag} is not in LAYER_FLAGS" for flag in sorted(found - wanted)
    ]


def main() -> int:
    if not LIB_DIR.is_dir():
        return report("libraries", [])

    found = {path.name for path in LIB_DIR.iterdir() if path.is_dir()}
    failures = directory_problems(found)

    for layer in sorted(found & set(LAYER_RANKS)):
        manifest = LIB_DIR / layer / "library.json"
        if not manifest.is_file():
            failures.append(f"lib/{layer}/ has no library.json")
            continue
        try:
            data = json.loads(manifest.read_text(encoding="utf-8-sig"))
        except json.JSONDecodeError as error:
            failures.append(f"lib/{layer}/library.json: {error}")
            continue
        failures.extend(library_problems(layer, data))

    if CMAKE_FILE.is_file():
        failures.extend(cmake_problems(CMAKE_FILE.read_text(encoding="utf-8-sig")))

    return report("libraries", failures)


if __name__ == "__main__":
    sys.exit(main())
