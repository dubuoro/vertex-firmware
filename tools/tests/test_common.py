"""Tests for the helpers the checks share."""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

import _common


class FindNm(unittest.TestCase):
    def test_the_platformio_package_wins_over_the_path(self):
        with tempfile.TemporaryDirectory() as home:
            bin_dir = Path(home) / ".platformio/packages/toolchain-x/bin"
            bin_dir.mkdir(parents=True)
            with mock.patch.object(_common.sys, "platform", "linux"):
                packaged = bin_dir / "x-elf-nm"
                packaged.touch()
                with mock.patch.object(Path, "home", return_value=Path(home)),                         mock.patch.object(_common.shutil, "which", return_value="/usr/bin/x-elf-nm"):
                    self.assertEqual(_common.find_nm("toolchain-x", "x-elf"), str(packaged))

    def test_without_the_package_the_path_is_used(self):
        with tempfile.TemporaryDirectory() as home:
            with mock.patch.object(_common.sys, "platform", "linux"),                     mock.patch.object(Path, "home", return_value=Path(home)),                     mock.patch.object(_common.shutil, "which", return_value="/usr/bin/x-elf-nm"):
                self.assertEqual(_common.find_nm("toolchain-x", "x-elf"), "/usr/bin/x-elf-nm")

    def test_with_neither_the_bare_name_is_returned(self):
        with tempfile.TemporaryDirectory() as home:
            with mock.patch.object(_common.sys, "platform", "linux"),                     mock.patch.object(Path, "home", return_value=Path(home)),                     mock.patch.object(_common.shutil, "which", return_value=None):
                self.assertEqual(_common.find_nm("toolchain-x", "x-elf"), "x-elf-nm")

    def test_windows_adds_exe(self):
        with tempfile.TemporaryDirectory() as home:
            with mock.patch.object(_common.sys, "platform", "win32"),                     mock.patch.object(Path, "home", return_value=Path(home)),                     mock.patch.object(_common.shutil, "which", return_value=None):
                self.assertEqual(_common.find_nm("toolchain-x", "x-elf"), "x-elf-nm.exe")


if __name__ == "__main__":
    unittest.main()
