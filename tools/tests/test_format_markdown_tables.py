"""Tests for the markdown table formatter.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_format_markdown_tables.py"`.
"""

import unittest

import format_markdown_tables as fmt

MESSY = "| A | Long header |\n| - | - |\n| `x` | y |\n"
ALIGNED = "| A   | Long header |\n| --- | ----------- |\n| `x` | y           |\n"


class FormatText(unittest.TestCase):
    def test_pads_every_column_to_the_widest_cell(self):
        self.assertEqual(fmt.format_text(MESSY), ALIGNED)

    def test_is_idempotent(self):
        self.assertEqual(fmt.format_text(ALIGNED), ALIGNED)

    def test_prose_around_a_table_is_untouched(self):
        text = "Intro | not a table\n\n" + MESSY + "\nAfter.\n"
        self.assertEqual(fmt.format_text(text), "Intro | not a table\n\n" + ALIGNED + "\nAfter.\n")

    def test_a_pipe_inside_backticks_is_not_a_separator(self):
        out = fmt.format_text("| Cell | B |\n| - | - |\n| `a|b` | c |\n")
        self.assertIn("| `a|b` | c   |", out)

    def test_line_endings_are_preserved(self):
        crlf = MESSY.replace("\n", "\r\n")
        self.assertEqual(fmt.format_text(crlf), ALIGNED.replace("\n", "\r\n"))

    def test_tables_in_fenced_code_are_left_alone(self):
        text = "```none\n" + MESSY + "```\n"
        self.assertEqual(fmt.format_text(text), text)

    def test_wide_characters_count_as_two_columns(self):
        out = fmt.format_text("| H | I |\n| - | - |\n| 漢 | x |\n")
        self.assertIn("| 漢  | x   |", out)

    def test_a_ragged_table_is_left_for_the_lint(self):
        text = "| A | B |\n| - | - |\n| only one |\n"
        self.assertEqual(fmt.format_text(text), text)


if __name__ == "__main__":
    unittest.main()
