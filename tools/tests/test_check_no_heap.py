"""Tests for the heap check."""

import unittest

import check_no_heap as no_heap


class HeapSymbols(unittest.TestCase):
    def test_a_clean_symbol_list_passes(self):
        self.assertEqual(no_heap.heap_symbols(["main", "memcpy", "_start", "_ZnwjPv"]), [])

    def test_the_malloc_family_is_caught(self):
        for name in ("malloc", "_malloc_r", "free", "_free_r", "realloc", "calloc"):
            self.assertEqual(no_heap.heap_symbols([name]), [name])

    def test_operator_new_and_delete_are_caught(self):
        for name in ("_Znwj", "_Znaj", "_ZdlPv", "_ZdaPv", "_ZdlPvj"):
            self.assertEqual(no_heap.heap_symbols([name]), [name])

    def test_repeats_collapse_and_the_list_is_sorted(self):
        self.assertEqual(no_heap.heap_symbols(["malloc", "free", "malloc"]), ["free", "malloc"])


if __name__ == "__main__":
    unittest.main()
