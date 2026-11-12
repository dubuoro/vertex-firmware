"""Tests for the double-precision check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_no_double.py"`.
"""

import unittest

import check_no_double as no_double


class DoubleRoutines(unittest.TestCase):
    def test_a_clean_symbol_list_passes(self):
        names = ["main", "sqrtf", "__aeabi_fadd", "__aeabi_uldivmod", "_start"]
        self.assertEqual(no_double.double_routines(names), [])

    def test_an_empty_list_passes(self):
        self.assertEqual(no_double.double_routines([]), [])

    def test_arithmetic_helpers_are_caught(self):
        for name in ("__aeabi_dadd", "__aeabi_dmul", "__aeabi_ddiv", "__aeabi_drsub"):
            self.assertEqual(no_double.double_routines([name]), [name])

    def test_conversions_are_caught(self):
        for name in ("__aeabi_f2d", "__aeabi_d2f", "__aeabi_d2iz", "__aeabi_i2d", "__aeabi_ul2d"):
            self.assertEqual(no_double.double_routines([name]), [name])

    def test_comparisons_are_caught(self):
        for name in ("__aeabi_dcmplt", "__aeabi_dcmpun", "__aeabi_cdcmple", "__aeabi_cdrcmple"):
            self.assertEqual(no_double.double_routines([name]), [name])

    def test_generic_libgcc_names_are_caught(self):
        for name in ("__adddf3", "__muldf3", "__extendsfdf2", "__fixdfsi", "__floatsidf",
                     "__ltdf2", "__unorddf2"):
            self.assertEqual(no_double.double_routines([name]), [name])

    def test_single_precision_helpers_are_not_flagged(self):
        names = ["__aeabi_fadd", "__aeabi_fmul", "__addsf3", "__aeabi_f2iz", "__aeabi_fcmplt",
                 "__aeabi_cfcmple", "__ltsf2"]
        self.assertEqual(no_double.double_routines(names), [])

    def test_integer_helpers_are_not_flagged(self):
        names = ["__aeabi_uldivmod", "__aeabi_lmul", "__aeabi_idiv", "__aeabi_ldivmod"]
        self.assertEqual(no_double.double_routines(names), [])

    def test_output_is_sorted_and_without_repeats(self):
        names = ["__muldf3", "__aeabi_dadd", "main", "__muldf3", "__aeabi_dadd"]
        self.assertEqual(no_double.double_routines(names), ["__aeabi_dadd", "__muldf3"])


if __name__ == "__main__":
    unittest.main()
