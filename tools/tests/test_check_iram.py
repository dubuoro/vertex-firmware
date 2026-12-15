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


    def test_a_template_name_is_read_whole(self):
        call = "call8\t42001234 <vertex::core::SpscRing<vertex::hal::CanFrame, 32u>::push(int)>\n"
        self.assertEqual(check_iram.call_targets(call),
                         {"vertex::core::SpscRing<vertex::hal::CanFrame, 32u>::push(int)"})

    def test_an_offset_after_a_template_name_is_dropped_and_an_operator_is_kept(self):
        calls = "call8\t40370100 <A<B<int> >::f(int)+0x1c>\ncall8\t40370200 <A::operator+(A)>\n"
        self.assertEqual(check_iram.call_targets(calls), {"A<B<int> >::f(int)", "A::operator+(A)"})

    def test_a_read_of_template_data_is_reported(self):
        text = "l32r\ta8, 40370a00 <f<int>(int)+0x10> (3c001000 <Table<int>::values>)\n"
        self.assertEqual(check_iram.flash_data_reads(text), ["0x3c001000 Table<int>::values"])


class LostCode(unittest.TestCase):
    # A padding byte after a jump: the linear decode reads one instruction across the next one,
    # which a branch reaches. Decoding again from that target shows it.
    FIRST = (
        "40370100:\tbeqz\ta2, 4037010c <f+0xc>\n"
        "40370103:\tj\t40370112 <f+0x12>\n"
        "4037010b:\tmovltz.s\tf14, f10, a0\n"
        "40370112:\tretw.n\n"
    )
    FROM_TARGET = "4037010c:\tl32r\ta8, 40370000 <x> (3c0288fc <STEP_PINS>)\n"

    def test_a_branch_target_that_was_not_decoded_is_found(self):
        self.assertEqual(check_iram.lost_targets(self.FIRST, 0x40370100, 0x40370120), {0x4037010C})

    def test_a_target_outside_the_function_is_not_one(self):
        text = "40370100:\tj\t40370400 <g>\n40370103:\tbreak\t1, 15\n"
        self.assertEqual(check_iram.lost_targets(text, 0x40370100, 0x40370120), set())

    def test_the_code_at_a_lost_target_is_decoded_again(self):
        dumps = {0x40370100: self.FIRST, 0x4037010C: self.FROM_TARGET}
        text = check_iram.whole_disassembly(lambda low, high: dumps[low], 0x40370100, 0x40370120)
        self.assertEqual(check_iram.flash_data_reads(text), ["0x3c0288fc STEP_PINS"])


class FindTool(unittest.TestCase):
    # The generic Xtensa objdump loses instructions after padding bytes.
    def test_the_tool_of_the_esp32s3_is_used(self):
        self.assertIn("xtensa-esp32s3-elf-objdump", Path(check_iram.find_tool("objdump")).name)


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

    def test_a_call_into_the_middle_of_a_function_is_a_misdecode_and_is_not_followed(self):
        functions = {"root": self.IRAM, "malloc": self.IRAM + 0x40}
        texts = {"root": "call0 403701f0 <malloc+0xb0>\n", "malloc": self.LITERAL}
        self.assertEqual(self.run_walk(functions, texts), [])

    def test_a_recursive_call_ends(self):
        functions = {"root": self.IRAM}
        self.assertEqual(self.run_walk(functions, {"root": "call8 40370100 <root>\n"}), [])

    def test_an_allowed_function_may_name_flash_strings(self):
        functions = {"root": self.IRAM, "vPortExitCritical": self.IRAM + 8}
        texts = {"root": "call8 40370108 <vPortExitCritical>\n", "vPortExitCritical": self.LITERAL}
        self.assertEqual(self.run_walk(functions, texts), [])

    def test_the_receive_function_of_the_can_driver_may_name_flash_strings(self):
        functions = {"root": self.IRAM, "twai_node_receive_from_isr": self.IRAM + 8}
        texts = {
            "root": "call8 40370108 <twai_node_receive_from_isr>\n",
            "twai_node_receive_from_isr": self.LITERAL,
        }
        self.assertEqual(self.run_walk(functions, texts), [])

    def test_a_root_given_by_its_bare_name_matches_its_overloads(self):
        functions = {"vertex::f(int)": self.IRAM}
        problems = self.run_walk(functions, {"vertex::f(int)": self.LITERAL}, roots=("vertex::f",))
        self.assertEqual(len(problems), 1)

if __name__ == "__main__":
    unittest.main()
