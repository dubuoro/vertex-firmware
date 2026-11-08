"""Layering check (CLAUDE.md non-negotiable 7, and 3 for the toolhead).

Three halves, all mechanical; the table they read is docs/architecture/overview.md §2:

  1. Vendor headers appear only inside targets/<image>/platform/. This keeps the control code portable
     enough to run on the host, which is the reason the safety-critical parts are testable
     without hardware.

  2. Dependencies point strictly downward. A layer includes only itself or a lower rank, so
     sibling modules of the same rank never include each other and the composition layers
     (app, toolhead) never include each other. Only a composition root reaches into a platform.

  3. An image compiles only the layers its target lists, and platformio.ini says the same. A layer may include another only if
     every target that contains it also contains the other; without this the toolhead could
     include motion, and the mistake would surface as a link error on the other board, not
     here. Separately, a few edges are forbidden outright (FORBIDDEN_EDGES). The `lib_ignore`
     of each firmware environment in platformio.ini must be exactly the layers outside its row
     of TARGETS, and the host environments must ignore none: the build and this table state
     one fact twice, and nothing else makes them agree (ADR 0001).

The vendor-header patterns deliberately mirror the include groups in .clang-format, so a
header the formatter treats as vendor is one this check treats as vendor too. Project
includes are matched in their canonical `vertex/<layer>/...` form; a bare `hal/...` is
vendor (ESP-IDF has one), ours is `vertex/hal/...`.

A directory under src/ or include/vertex/ that is not in LAYER_RANKS is an error, not an
unchecked layer: a new layer is an architecture decision and starts in the table.
"""

import configparser
import re
import sys

from _common import REPO_ROOT, iter_cxx_files, read_lines, relative, report

# A file may include from its own layer or a strictly lower rank.
LAYER_RANKS = {
    "core": 0,
    "hal": 1,
    "motion": 2,
    "thermal": 2,
    "gcode": 2,
    "proto": 2,
    "storage": 2,
    "app": 3,
    "toolhead": 3,
    "web": 4,
}

# The layers each firmware image compiles.
TARGETS = {
    "esp32s3": {
        "core", "hal", "proto", "thermal", "motion", "gcode", "storage", "app", "web",
    },
    "stm32g0": {"core", "hal", "proto", "thermal", "toolhead"},
}

# Environments that compile every layer (the host runs both boards against a simulated bus).
HOST_ENVIRONMENTS = ("native", "native-test")

# (layer, include pattern) pairs that are never allowed, whatever the ranks say. thermal is
# the heater protection on both boards and must not depend on the bus (overview §2): the
# toolhead cuts its own heater without asking the main board.
FORBIDDEN_EDGES = (
    ("thermal", re.compile(r"^vertex/proto/")),
    # Interfaces are I-prefixed (ICanBus.hpp); match both spellings.
    ("thermal", re.compile(r"^vertex/hal/I?[Cc]an")),
)

# Tests and the checks themselves may reach anywhere. So may the composition root of each image
# (targets/<image>/ outside its platform/ directory), handled in classify().
UNRESTRICTED_DIRS = ("test", "tools")

VENDOR_PATTERNS = (
    re.compile(r"^(driver|freertos|esp_|esp32|soc|hal|nvs|sdmmc|xtensa|rom)/"),
    re.compile(r"^(esp_|nvs|sdmmc|sdkconfig)"),
    re.compile(r"^(stm32|core_cm|cmsis|system_stm32)", re.IGNORECASE),
    re.compile(r"^(FreeRTOS|task|queue|semphr|portmacro)\.h$"),
)

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]')


def is_vendor(header: str) -> bool:
    return any(pattern.search(header) for pattern in VENDOR_PATTERNS)


def classify(rel_path: str):
    """Return (kind, layer) for a repository-relative path."""
    parts = rel_path.split("/")
    top = parts[0]

    if top in UNRESTRICTED_DIRS:
        return "unrestricted", None
    if top == "targets" and len(parts) > 2 and parts[2] == "platform":
        return "platform", None
    if top == "targets":
        return "unrestricted", None
    if top == "lib" and len(parts) > 2:
        return "layer", parts[1]
    return "other", None


def included_layer(header: str):
    """The layer a project include targets, or None if it is not a project include.

    An unknown layer name is returned as is, so the caller can report it.
    """
    parts = header.split("/")
    if len(parts) > 2 and parts[0] == "vertex":
        return parts[1]
    return None


def shares_every_target(layer: str, target: str) -> bool:
    """True if every image that compiles `layer` also compiles `target`."""
    return all(target in layers for layers in TARGETS.values() if layer in layers)


def check_include(rel: str, number: int, header: str):
    """Problems with one `#include` in the file at `rel`; the unit the tests exercise."""
    kind, layer = classify(rel)
    problems = []

    if is_vendor(header) and kind != "platform":
        problems.append(f"{rel}:{number}: vendor header '{header}' outside targets/<image>/platform/")

    if "platform/" in header and kind not in ("platform", "unrestricted"):
        problems.append(f"{rel}:{number}: '{header}' reaches into a platform")

    if kind != "layer":
        return problems

    if layer not in LAYER_RANKS:
        problems.append(f"{rel}:{number}: '{layer}/' is not a layer in LAYER_RANKS")
        return problems

    for edge_layer, pattern in FORBIDDEN_EDGES:
        if layer == edge_layer and pattern.search(header):
            problems.append(f"{rel}:{number}: {layer}/ must not include '{header}'")

    target = included_layer(header)
    if target is None or target == layer:
        return problems

    if target not in LAYER_RANKS:
        problems.append(f"{rel}:{number}: '{header}' names a layer not in LAYER_RANKS")
    elif LAYER_RANKS[target] > LAYER_RANKS[layer]:
        problems.append(f"{rel}:{number}: upward dependency; {layer}/ includes {target}/")
    elif LAYER_RANKS[target] == LAYER_RANKS[layer]:
        problems.append(f"{rel}:{number}: sibling dependency; {layer}/ includes {target}/")
    elif not shares_every_target(layer, target):
        problems.append(
            f"{rel}:{number}: {layer}/ includes {target}/, which not every image that "
            f"compiles {layer}/ contains"
        )

    return problems


def parse_lib_ignore(text: str):
    """Map environment name to the set of layers its `lib_ignore` lists.

    An environment without the option maps to the empty set. Values may be comma- or
    newline-separated, as PlatformIO allows both.
    """
    parser = configparser.ConfigParser(interpolation=None, strict=False)
    parser.read_string(text)
    ignored = {}
    for section in parser.sections():
        if not section.startswith("env:"):
            continue
        value = parser[section].get("lib_ignore", "")
        items = re.split(r"[,\n]", value)
        ignored[section[len("env:") :]] = {item.strip() for item in items if item.strip()}
    return ignored


def lib_ignore_problems(text: str):
    """Disagreements between platformio.ini's `lib_ignore` and the TARGETS table."""
    ignored = parse_lib_ignore(text)
    problems = []

    for image, layers in TARGETS.items():
        if image not in ignored:
            problems.append(f"platformio.ini: no [env:{image}] for the {image} image")
            continue
        expected = set(LAYER_RANKS) - layers
        actual = ignored[image]
        for layer in sorted(expected - actual):
            problems.append(f"platformio.ini: [env:{image}] compiles {layer}/, which TARGETS leaves out")
        for layer in sorted(actual - expected):
            problems.append(f"platformio.ini: [env:{image}] ignores {layer}/, which TARGETS includes")

    for name in HOST_ENVIRONMENTS:
        for layer in sorted(ignored.get(name, set())):
            problems.append(f"platformio.ini: [env:{name}] ignores {layer}/; the host compiles every layer")

    return problems


def main() -> int:
    failures = []

    ini = REPO_ROOT / "platformio.ini"
    if ini.is_file():
        failures.extend(lib_ignore_problems(ini.read_text(encoding="utf-8-sig")))

    for path in iter_cxx_files():
        rel = relative(path)
        for number, line in enumerate(read_lines(path), start=1):
            match = INCLUDE_RE.match(line)
            if match:
                failures.extend(check_include(rel, number, match.group(1)))

    return report("layering", failures)


if __name__ == "__main__":
    sys.exit(main())
