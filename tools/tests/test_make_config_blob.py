"""Tests for the configuration blob script."""

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import make_config_blob as maker

# The bytes of test/test_blob for the same values: the two sides of one layout.
EXPECTED = (
    "565458430500b900010000000000a042000000000000005c430000964300803b"
    "457003b8010000c8410000a040000080400000a042000000000000005c430000"
    "964300803b457003b8010000c8410000a040000080400000a042000000000000"
    "005c430000964300803b457003b8010000c8410000a0400000804000e0764500"
    "50c3470000a0410000803f0000c8420000dc4200e076450050c3470000a04100"
    "00803f0000c8420000c84358022c010000f04100007a440000a040cdcccc3dcd"
    "cc4c3e6400760036c6"
)

BENCH = Path(__file__).resolve().parents[1] / "config_bench.json"


def sample():
    axis = dict(zip(maker.AXIS_FIELDS,
                    (80.0, False, 0.0, 220.0, 300.0, 3000.0, 880, 440, 25.0, 5.0, 4.0)))
    heater = dict(zip(maker.HEATER_FIELDS, (3950.0, 100000.0, 20.0, 1.0, 100.0)))
    return {
        "x": axis, "y": dict(axis), "z": dict(axis), "bed": dict(heater, max_temp_c=110.0),
        "hotend": dict(heater), "extruder": {
            "steps_per_mm": 400.0, "run_current_ma": 600, "hold_current_ma": 300,
            "max_speed_mm_s": 30.0, "max_accel_mm_s2": 1000.0, "max_jump_mm_s": 5.0,
            "pressure_advance_max_s": 0.1,
        }, "part_fan": {"min_duty": 0.2, "kick_ms": 100},
    }


class EncodeTest(unittest.TestCase):
    def test_writes_the_bytes_the_firmware_writes(self):
        self.assertEqual(maker.encode(sample(), 1).hex(), EXPECTED)

    def test_refuses_a_missing_field(self):
        config = sample()
        del config["x"]["max_mm"]
        with self.assertRaisesRegex(ValueError, "max_mm"):
            maker.encode(config, 1)

    def test_refuses_an_unknown_field(self):
        config = sample()
        config["bed"]["pid_k"] = 1.0
        with self.assertRaisesRegex(ValueError, "pid_k"):
            maker.encode(config, 1)

    def test_refuses_the_bed_limit_on_the_hotend(self):
        config = sample()
        config["hotend"]["max_temp_c"] = 300.0
        with self.assertRaisesRegex(ValueError, "hotend.*max_temp_c"):
            maker.encode(config, 1)

    def test_a_number_too_large_for_a_float_is_an_error_message(self):
        config = sample()
        config["x"]["max_mm"] = 1e39
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "config.json"
            source.write_text(json.dumps(config), encoding="utf-8")
            argv = ["make_config_blob.py", str(source), str(Path(directory) / "config.bin")]
            output = io.StringIO()
            with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(output):
                self.assertEqual(maker.main(), 1)
        self.assertIn("make_config_blob:", output.getvalue())

    def test_the_bench_file_has_exactly_the_fields(self):
        self.assertEqual(len(maker.encode(json.loads(BENCH.read_text(encoding="utf-8")), 1)), 201)


if __name__ == "__main__":
    unittest.main()
