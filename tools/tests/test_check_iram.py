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



class FlashDataReads(unittest.TestCase):
    TABLE = "40370abc:\tl32r\ta8, 40370a00 <abortNow+0x10> (3c0288fc <STEP_PINS>)\n"

    def test_a_literal_into_the_data_window_is_reported(self):
        self.assertEqual(check_iram.flash_data_reads(self.TABLE), ["0x3c0288fc STEP_PINS"])

    def test_a_literal_in_internal_ram_is_not(self):
        text = "l32r\ta8, 40370a00 <f+0x10> (3fc90000 <g_state>)\n"
        self.assertEqual(check_iram.flash_data_reads(text), [])

    def test_the_mask_constant_is_not_a_pointer(self):
        text = "l32r\ta8, 40370a00 <f+0x10> (3dffffff <x>)\n"
        self.assertEqual(check_iram.flash_data_reads(text), [])

    def test_call_targets_are_listed_and_indirect_calls_are_not(self):
        text = "call8\t40370100 <helper>\ncallx8\ta8\ncall0\t40001000 <__divdi3+0x4>\n"
        self.assertEqual(check_iram.call_targets(text), {"helper", "__divdi3"})


class ReachableProblems(unittest.TestCase):
    IRAM = check_iram.IRAM_LOW + 0x100
    LITERAL = "l32r\ta8, 40370a00 <f+0x10> (3c0288fc <STEP_PINS>)\n"

    def run_walk(self, functions, texts, roots=("root",)):
        return check_iram.reachable_problems(list(roots), functions, lambda name: texts.get(name, ""))

    def test_a_flash_read_two_calls_down_is_reported_with_the_function_that_makes_it(self):
        functions = {"root": self.IRAM, "mid": self.IRAM + 8, "leaf": self.IRAM + 16}
        texts = {"root": "call8 40370108 <mid>\n", "mid": "call8 40370110 <leaf>\n", "leaf": self.LITERAL}
        problems = self.run_walk(functions, texts)
        self.assertEqual(len(problems), 1)
        self.assertIn("leaf: reads 0x3c0288fc STEP_PINS", problems[0])

    def test_a_call_into_flash_is_reported(self):
        functions = {"root": self.IRAM, "slow": 0x42000100}
        problems = self.run_walk(functions, {"root": "call8 42000100 <slow>\n"})
        self.assertEqual(len(problems), 1)
        self.assertIn("calls slow, which is in flash", problems[0])

    def test_rom_callees_and_clean_functions_pass(self):
        functions = {"root": self.IRAM, "rom_fn": 0x40001000}
        self.assertEqual(self.run_walk(functions, {"root": "call0 40001000 <rom_fn>\n"}), [])

    def test_a_recursive_call_ends(self):
        functions = {"root": self.IRAM}
        self.assertEqual(self.run_walk(functions, {"root": "call8 40370100 <root>\n"}), [])

    def test_an_allowed_function_may_name_flash_strings(self):
        functions = {"root": self.IRAM, "vPortExitCritical": self.IRAM + 8}
        texts = {"root": "call8 40370108 <vPortExitCritical>\n", "vPortExitCritical": self.LITERAL}
        self.assertEqual(self.run_walk(functions, texts), [])

    def test_a_root_given_by_its_bare_name_matches_its_overloads(self):
        functions = {"vertex::f(int)": self.IRAM}
        problems = self.run_walk(functions, {"vertex::f(int)": self.LITERAL}, roots=("vertex::f",))
        self.assertEqual(len(problems), 1)

if __name__ == "__main__":
    unittest.main()
