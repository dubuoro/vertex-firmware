"""Tests for the `double` token check."""

import unittest

import check_double_token


def problems(source: str):
    return check_double_token.double_problems(source.split("\n"))


class DoubleProblems(unittest.TestCase):
    def test_a_declaration_is_reported_with_its_line(self):
        self.assertEqual([n for n, _ in problems("int a;\ndouble x = 1.0;")], [2])

    def test_a_cast_and_a_return_type_are_reported(self):
        self.assertEqual(len(problems("auto f() -> double;\nfloat g = (double)h;")), 2)

    def test_a_comment_is_not_reported(self):
        self.assertEqual(problems("// no double here\nint a; /* double */"), [])

    def test_a_multiline_block_comment_keeps_line_numbers(self):
        self.assertEqual([n for n, _ in problems("/* a\ndouble\n*/\ndouble x;")], [4])

    def test_a_string_and_a_char_are_not_reported(self):
        self.assertEqual(problems('const char* s = "double // x";\nchar c = \'d\';'), [])

    def test_a_slash_slash_inside_a_string_does_not_hide_code(self):
        self.assertEqual(len(problems('f("//"); double x;')), 1)

    def test_a_string_containing_the_letter_n_is_blanked(self):
        self.assertEqual(problems('puts("an double");'), [])

    def test_slashes_in_a_string_with_an_n_do_not_hide_code(self):
        self.assertEqual(len(problems('const char* u = "unit://x"; double d;')), 1)

    def test_an_escaped_quote_stays_inside_the_string(self):
        self.assertEqual(problems('const char* s = "say \\"double\\" now";'), [])

    def test_digit_separators_do_not_hide_code(self):
        self.assertEqual(len(problems("x = 1'000; double y; z = 2'000;")), 1)

    def test_part_of_another_identifier_is_not_reported(self):
        self.assertEqual(problems("int double_buffer; int redoubled; int x_double;"), [])


if __name__ == "__main__":
    unittest.main()
