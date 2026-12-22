"""The toolhead image that the main board carries (ADR 0022).

The build of the toolhead writes its build identifier beside firmware.bin, and the build of the main
board turns the image into a header, refusing one that is not of the sources being built: a stale
image is a build error and not an ERROR on the machine.
"""

from pathlib import Path

IDENTIFIER = "firmware.id"


class Stale(Exception):
    pass


def write_identifier(build_dir: Path, identifier: int) -> None:
    (Path(build_dir) / IDENTIFIER).write_text(f"{identifier:08X}\n")


def header(build_dir: Path, identifier: int) -> str:
    """The C++ header that holds the image of `build_dir`, built from the sources `identifier`."""
    image = Path(build_dir) / "firmware.bin"
    mark = Path(build_dir) / IDENTIFIER
    if not image.is_file() or not mark.is_file() or mark.read_text().strip() != f"{identifier:08X}":
        raise Stale(f"no toolhead image of these sources in {build_dir}: build the toolhead first")
    data = image.read_bytes()
    rows = [", ".join(f"0x{b:02X}" for b in data[i : i + 16]) for i in range(0, len(data), 16)]
    return (
        "#pragma once\n\n#include <cstdint>\n\n"
        "// Written by tools/pio_toolhead_image.py.\n"
        "inline constexpr uint8_t VERTEX_TOOLHEAD_IMAGE[] = {\n    " + ",\n    ".join(rows) + "};\n"
    )
