"""Tests for the sdkconfig check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_sdkconfig.py"`.
"""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

import check_sdkconfig as sdkconfig


def parse(text: str) -> dict:
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "sdkconfig.test"
        path.write_text(text, encoding="utf-8")
        return sdkconfig.settings(path)


class Settings(unittest.TestCase):
    def test_reads_values_and_skips_comments(self):
        found = parse("# comment\nCONFIG_A=y\n\nCONFIG_B=240\n")
        self.assertEqual(found, {"CONFIG_A": "y", "CONFIG_B": "240"})

    def test_a_not_set_comment_is_a_false_boolean(self):
        self.assertEqual(parse("# CONFIG_A is not set\n"), {"CONFIG_A": "n"})

    def test_a_byte_order_mark_does_not_hide_the_first_key(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "sdkconfig.defaults"
            path.write_bytes("﻿CONFIG_A=y\n".encode("utf-8"))
            self.assertEqual(sdkconfig.settings(path), {"CONFIG_A": "y"})


class Disagreements(unittest.TestCase):
    def test_agreement_reports_nothing(self):
        self.assertEqual(list(sdkconfig.disagreements({"A": "y"}, {"A": "y", "B": "1"})), [])

    def test_a_different_value_is_reported(self):
        self.assertEqual(
            list(sdkconfig.disagreements({"A": "240"}, {"A": "160"})), [("A", "160", "240")]
        )

    def test_a_missing_key_is_reported(self):
        self.assertEqual(list(sdkconfig.disagreements({"A": "y"}, {})), [("A", "absent", "y")])

    def test_a_disabled_option_the_generated_file_omits_agrees(self):
        self.assertEqual(list(sdkconfig.disagreements({"A": "n"}, {})), [])


OFF = {"CONFIG_ESP_WIFI_NVS_ENABLED": "n", "CONFIG_LWIP_DHCP_RESTORE_LAST_IP": "n"}


class Forbidden(unittest.TestCase):
    def test_both_writers_off_reports_nothing(self):
        self.assertEqual(sdkconfig.forbidden(OFF), [])

    def test_a_writer_that_is_on_is_reported(self):
        have = {**OFF, "CONFIG_ESP_WIFI_NVS_ENABLED": "y"}
        self.assertEqual(sdkconfig.forbidden(have), [("CONFIG_ESP_WIFI_NVS_ENABLED", "y")])

    def test_an_absent_key_is_reported_since_the_idf_default_may_be_on(self):
        self.assertEqual(
            sdkconfig.forbidden({}),
            [(key, "absent") for key in OFF],
        )


class Main(unittest.TestCase):
    def test_fails_when_the_defaults_leave_a_writer_on(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "sdkconfig.defaults").write_text("CONFIG_A=y\n", encoding="utf-8")
            with mock.patch.multiple(
                sdkconfig, ROOT=root, DEFAULTS=root / "sdkconfig.defaults"
            ), mock.patch("builtins.print"):
                self.assertEqual(sdkconfig.main(), 1)


if __name__ == "__main__":
    unittest.main()
