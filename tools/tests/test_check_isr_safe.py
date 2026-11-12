"""Tests for the ISR-safe check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_isr_safe.py"`.
"""

import unittest

import check_isr_safe

MACRO = check_isr_safe.PLACEMENT_MACRO
MARKER = "// ISR-SAFE"


def problem_lines(lines):
    return [number for number, _ in check_isr_safe.isr_safe_problems(lines)]


class Pairing(unittest.TestCase):
    def test_marker_and_macro_on_the_same_line_pass(self):
        self.assertEqual(problem_lines([f"{MACRO} void f(); {MARKER}"]), [])

    def test_marker_on_the_line_above_passes(self):
        self.assertEqual(problem_lines([MARKER, f"{MACRO} void f();"]), [])

    def test_marker_with_a_reason_passes(self):
        self.assertEqual(problem_lines([f"{MARKER}: step interrupt", f"{MACRO} void f();"]), [])

    def test_marker_three_non_blank_lines_above_passes(self):
        lines = [MARKER, "// a", "// b", f"{MACRO} void f();"]
        self.assertEqual(problem_lines(lines), [])

    def test_marker_four_non_blank_lines_above_fails(self):
        lines = [MARKER, "// a", "// b", "// c", f"{MACRO} void f();"]
        self.assertEqual(problem_lines(lines), [1, 5])

    def test_blank_lines_do_not_count_toward_the_window(self):
        lines = [MARKER, "", "// a", "", "", "// b", "", f"{MACRO} void f();"]
        self.assertEqual(problem_lines(lines), [])


class Unpaired(unittest.TestCase):
    def test_marker_without_the_macro_fails(self):
        self.assertEqual(problem_lines([MARKER, "void f();"]), [1])

    def test_macro_without_the_marker_fails(self):
        self.assertEqual(problem_lines([f"{MACRO} void f();"]), [1])

    def test_only_the_wrong_function_is_reported(self):
        lines = [
            MARKER,
            f"{MACRO} void good();",
            "",
            "void other();",
            "",
            "// unrelated",
            "int x;",
            "int y;",
            "int z;",
            f"{MACRO} void bad();",
        ]
        problems = check_isr_safe.isr_safe_problems(lines)
        self.assertEqual([number for number, _ in problems], [10])
        self.assertIn(MACRO, problems[0][1])


class NotAUse(unittest.TestCase):
    def test_the_define_line_alone_is_not_a_use(self):
        self.assertEqual(problem_lines([f"#define {MACRO} IRAM_ATTR"]), [])

    def test_a_define_with_space_after_the_hash_is_not_a_use(self):
        self.assertEqual(problem_lines([f"#  define {MACRO} IRAM_ATTR"]), [])

    def test_undef_and_conditionals_are_not_uses(self):
        for line in (
            f"#undef {MACRO}",
            f"#ifdef {MACRO}",
            f"#ifndef {MACRO}",
            f"#if defined({MACRO})",
        ):
            self.assertEqual(problem_lines([line]), [], line)

    def test_prose_mentioning_the_words_is_not_a_marker(self):
        lines = ["// see the ISR-SAFE rule", "// ISR-SAFE is checked in CI", "void f();"]
        self.assertEqual(problem_lines(lines), [])

    def test_an_identifier_containing_the_macro_name_is_not_a_use(self):
        self.assertEqual(problem_lines([f"int MY_{MACRO}_X = 1;"]), [])

    def test_a_file_with_neither_token_has_no_problems(self):
        self.assertEqual(problem_lines(["int main() {}", ""]), [])


if __name__ == "__main__":
    unittest.main()
