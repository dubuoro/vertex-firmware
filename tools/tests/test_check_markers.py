"""Tests for the marker check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_markers.py"`.

The type words are built from fragments for the reason check_markers.py gives: a literal
one in this file would itself be scanned as a marker.
"""

import unittest

import check_markers

TODO = "TO" + "DO"
FIXME = "FIX" + "ME"
BUG = "BU" + "G"
RESEARCH = "RESEAR" + "CH"


class MarkerProblems(unittest.TestCase):
    def test_a_marker_with_an_issue_number_is_accepted(self):
        for word in (TODO, FIXME, BUG, RESEARCH):
            self.assertEqual(check_markers.marker_problems(f"// {word}(#123): why"), [])

    def test_a_marker_with_no_reference_is_reported(self):
        problems = check_markers.marker_problems(f"// {TODO}: later")
        self.assertEqual(problems, [f"{TODO} carries no issue number"])

    def test_the_old_identifier_scheme_is_no_longer_a_reference(self):
        problems = check_markers.marker_problems(f"// {TODO}(MOT-014): later")
        self.assertEqual(len(problems), 1)
        self.assertIn("not an issue reference", problems[0])

    def test_a_malformed_number_is_reported(self):
        for reference in ("#", "#12a", "123", "# 12", ""):
            problems = check_markers.marker_problems(f"// {BUG}({reference}): x")
            self.assertEqual(len(problems), 1, reference)

    def test_prose_without_a_colon_is_not_a_marker(self):
        self.assertEqual(check_markers.marker_problems(f"see the {TODO} list in the wiki"), [])

    def test_a_word_inside_another_word_is_not_a_marker(self):
        self.assertEqual(check_markers.marker_problems("DE" + BUG + ": value is 3"), [])

    def test_two_markers_on_one_line_are_both_judged(self):
        line = f"// {TODO}(#1): a  {FIXME}: b"
        self.assertEqual(
            check_markers.marker_problems(line), [f"{FIXME} carries no issue number"]
        )


if __name__ == "__main__":
    unittest.main()
