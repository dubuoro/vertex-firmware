"""Write the binary machine configuration from a JSON file, for the bench (configuration section 2).

    python tools/make_config_blob.py tools/config_bench.json build/config.bin

The output is one copy of the `config` partition. Writing it to the board is a flash operation and
needs the approval that every flash needs; with the layout of `partitions.csv` the first copy is at
0x24000:

    esptool --chip esp32s3 write_flash 0x24000 build/config.bin

The firmware uses the newer of its two copies, so the sequence has to be above that of a copy
already on the board. The values are range-checked by the firmware, which refuses to move on a bad
one; this script only refuses a file that does not hold exactly the fields.

The layout repeats `storage/MachineConfigBlob.hpp`. A test on each side holds the same bytes, so a
change of one without the other fails.
"""

import argparse
import json
import struct
import sys
import zlib
from pathlib import Path

MAGIC = 0x43585456  # "VTXC"
FORMAT_VERSION = 5
AXES = ("x", "y", "z")

AXIS_FIELDS = (
    "steps_per_mm", "invert_direction", "min_mm", "max_mm", "max_speed_mm_s", "max_accel_mm_s2",
    "run_current_ma", "hold_current_ma", "homing_fast_mm_s", "homing_slow_mm_s",
    "homing_retract_mm",
)
HEATER_FIELDS = ("thermistor_beta", "thermistor_r25_ohm", "pid_kp", "pid_ki", "pid_kd")
# The hotend has no limit here: the toolhead compiles its own in (configuration section 5).
BED_FIELDS = HEATER_FIELDS + ("max_temp_c",)
EXTRUDER_FIELDS = (
    "steps_per_mm", "run_current_ma", "hold_current_ma", "max_speed_mm_s", "max_accel_mm_s2",
    "max_jump_mm_s", "pressure_advance_max_s",
)
FAN_FIELDS = ("min_duty", "kick_ms")
TOP_FIELDS = AXES + ("bed", "hotend", "extruder", "part_fan")


def _fields(name: str, values: dict, expected) -> list:
    """The values in layout order, refusing a missing or an unknown field."""
    if set(values) != set(expected):
        missing = sorted(set(expected) - set(values))
        unknown = sorted(set(values) - set(expected))
        raise ValueError(f"{name}: missing {missing}, unknown {unknown}")
    return [values[field] for field in expected]


def encode(config: dict, sequence: int) -> bytes:
    _fields("configuration", config, TOP_FIELDS)
    payload = b""
    for axis in AXES:
        payload += struct.pack("<fB4f2H3f", *_fields(axis, config[axis], AXIS_FIELDS))
    # The limit of the bed follows its parameters, which is the order of the layout.
    payload += struct.pack("<6f", *_fields("bed", config["bed"], BED_FIELDS))
    payload += struct.pack("<5f", *_fields("hotend", config["hotend"], HEATER_FIELDS))
    payload += struct.pack("<f2H4f", *_fields("extruder", config["extruder"], EXTRUDER_FIELDS))
    payload += struct.pack("<fH", *_fields("part_fan", config["part_fan"], FAN_FIELDS))
    body = struct.pack("<IHHI", MAGIC, FORMAT_VERSION, len(payload), sequence) + payload
    return body + struct.pack("<I", zlib.crc32(body))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path, help="the configuration as JSON")
    parser.add_argument("output", type=Path, help="the blob to write")
    parser.add_argument("--sequence", type=int, default=1, help="default 1")
    args = parser.parse_args()
    try:
        blob = encode(json.loads(args.config.read_text(encoding="utf-8")), args.sequence)
    except (OSError, OverflowError, ValueError, TypeError, struct.error) as error:
        print(f"make_config_blob: {error}")
        return 1
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(blob)
    print(f"{args.output}: {len(blob)} bytes, sequence {args.sequence}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
