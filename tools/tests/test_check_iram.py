"""Tests for the IRAM placement check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_iram.py"`.
"""

import tempfile
import unittest
from pathlib import Path

import check_iram


class RequiredSymbols(unittest.TestCase):
    def test_comments_and_blank_lines_are_ignored(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "iram_symbols.txt"
            path.write_text("# header\n\nsqrtf  # libm\nvertex::A::b\n", encoding="utf-8")
            self.assertEqual(check_iram.required_symbols(path), ["sqrtf", "vertex::A::b"])


class Misplaced(unittest.TestCase):
    INSIDE = check_iram.IRAM_LOW + 0x100

    def test_a_symbol_in_iram_passes(self):
        self.assertEqual(check_iram.misplaced(["f"], {"f": [self.INSIDE]}), [])

    def test_a_symbol_in_flash_is_reported(self):
        failures = check_iram.misplaced(["f"], {"f": [0x42000000]})
        self.assertEqual(len(failures), 1)
        self.assertIn("outside IRAM", failures[0])

    def test_a_symbol_missing_from_the_image_is_reported(self):
        failures = check_iram.misplaced(["f"], {})
        self.assertEqual(len(failures), 1)
        self.assertIn("not in the image", failures[0])

    def test_the_upper_bound_is_exclusive(self):
        self.assertEqual(len(check_iram.misplaced(["f"], {"f": [check_iram.IRAM_HIGH]})), 1)

    def test_an_overload_in_flash_is_not_masked_by_one_in_iram(self):
        nm = f"{check_iram.IRAM_LOW + 0x10:08x} T vertex::f(int)\n42000020 T vertex::f(float)\n"
        found = check_iram.parse_nm(nm)
        self.assertEqual(len(check_iram.misplaced(["vertex::f"], found)), 1)
        self.assertEqual(check_iram.misplaced(["vertex::f(int)"], found), [])
        self.assertEqual(len(check_iram.misplaced(["vertex::f(float)"], found)), 1)


class BareName(unittest.TestCase):
    def test_a_plain_function_loses_its_parameters(self):
        self.assertEqual(check_iram.bare_name("vertex::f(int, float)"), "vertex::f")

    def test_an_anonymous_namespace_is_kept(self):
        full = "(anonymous namespace)::fillBuffer(unsigned long long, unsigned char*)"
        self.assertEqual(check_iram.bare_name(full), "(anonymous namespace)::fillBuffer")

    def test_operator_call_and_const_are_handled(self):
        self.assertEqual(check_iram.bare_name("A::operator()(int) const"), "A::operator()")

    def test_nested_parentheses_in_parameters_are_skipped(self):
        self.assertEqual(check_iram.bare_name("g(void (*)(int))"), "g")

    def test_a_name_without_parameters_is_unchanged(self):
        self.assertEqual(check_iram.bare_name("sqrtf"), "sqrtf")

    def test_an_anonymous_namespace_function_can_be_looked_up_by_bare_name(self):
        nm = f"{check_iram.IRAM_LOW + 0x10:08x} t (anonymous namespace)::fillBuffer(unsigned char*)\n"
        found = check_iram.parse_nm(nm)
        self.assertEqual(check_iram.misplaced(["(anonymous namespace)::fillBuffer"], found), [])


if __name__ == "__main__":
    unittest.main()
