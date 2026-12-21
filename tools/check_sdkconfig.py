"""Fail if a generated sdkconfig disagrees with `sdkconfig.defaults`.

ESP-IDF seeds `sdkconfig.<env>` from `sdkconfig.defaults` **once**. After that the generated
file is the build's authority and the tracked one is ignored: a setting added to the
defaults does not appear, and a setting removed from them does not go away. The generated
files are not tracked, so nobody reviews them.

That is a measurement problem, not a tidiness one. Cycle counts quoted against 240 MHz and
an IRAM-safe interrupt the step stream depends on both live only in `sdkconfig.defaults`;
an image built from a stale generated config can differ in exactly those and say nothing.
The previous codebase hit it: a removed size-optimisation option kept being applied from a
generated file and the image came out 72 KB smaller than the tracked configuration asked for.

The fix when this fails is to delete the named `sdkconfig.<env>` and rebuild.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULTS = ROOT / "sdkconfig.defaults"


def settings(path: Path) -> dict:
    """Every `KEY=value` in a config file, ignoring comments and blank lines.

    utf-8-sig: a defaults file saved on Windows may start with a byte-order mark, which
    would otherwise glue itself to the first key and make that one setting always disagree.
    """
    found = {}
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()

        # A false boolean is written as a comment, not as `=n`. Reading it as absent would
        # report every disabled option as a disagreement.
        if line.startswith("#") and line.endswith(" is not set"):
            found[line[1:-len(" is not set")].strip()] = "n"
            continue

        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        found[key.strip()] = value.strip()
    return found


def disagreements(wanted: dict, have: dict):
    """(key, actual, wanted) for every setting `have` does not carry as `wanted` says.

    A key the defaults set to `n` and the generated file simply omits agrees: ESP-IDF
    leaves a disabled option out of some generated forms.
    """
    for key, value in wanted.items():
        actual = have.get(key)
        if actual == value or (actual is None and value == "n"):
            continue
        yield key, actual if actual is not None else "absent", value


# Components of ESP-IDF that write to the flash on their own once the network runs (ADR 0014).
# Both default to on, so each has to be written as off.
MUST_BE_OFF = ("CONFIG_ESP_WIFI_NVS_ENABLED", "CONFIG_LWIP_DHCP_RESTORE_LAST_IP")


def forbidden(have: dict) -> list:
    """(key, actual) for every writer of MUST_BE_OFF that `have` does not switch off."""
    return [(key, have.get(key, "absent")) for key in MUST_BE_OFF if have.get(key) != "n"]


def main() -> int:
    # No defaults file means this repository has no ESP-IDF image yet; nothing to compare.
    if not DEFAULTS.exists():
        print("sdkconfig: OK (no sdkconfig.defaults yet)")
        return 0

    wanted = settings(DEFAULTS)
    problems = [
        f"  {DEFAULTS.name}: {key} is {actual}, it writes to the flash and has to be n"
        for key, actual in forbidden(wanted)
    ]
    checked = 0

    for path in sorted(ROOT.glob("sdkconfig.*")):
        if path.name == "sdkconfig.defaults":
            continue

        checked += 1
        have = settings(path)
        for key, actual, value in disagreements(wanted, have):
            problems.append(f"  {path.name}: {key} is {actual}, defaults say {value}")

    if problems:
        print(f"sdkconfig: {len(problems)} problem(s)")
        for problem in problems:
            print(problem)
        print("  delete the generated sdkconfig.<env> and rebuild")
        return 1

    # Nothing generated yet is not a failure: a clean checkout has no generated configs, and
    # CI builds them before anything can be stale.
    print(f"sdkconfig: OK ({checked} generated config(s) checked)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
