"""Tests for the heap token check."""

import unittest

import check_heap_token


def problems(source: str):
    return check_heap_token.heap_problems(source.split("\n"))


class HeapProblems(unittest.TestCase):
    def test_new_and_array_new_are_reported_with_their_line(self):
        self.assertEqual([n for n, _ in problems("int a;\nauto* p = new Foo;")], [2])
        self.assertEqual(len(problems("auto* p = new char[8];")), 1)

    def test_delete_is_reported(self):
        self.assertEqual(len(problems("delete p;")), 1)
        self.assertEqual(len(problems("delete[] p;")), 1)

    def test_malloc_family_is_reported(self):
        for call in ("malloc(4)", "calloc(1, 4)", "realloc(p, 8)", "free(p)", "aligned_alloc(8, 8)"):
            self.assertEqual(len(problems(f"void* p = {call};")), 1, call)

    def test_placement_new_is_allowed(self):
        self.assertEqual(problems("new (storage) Foo(1);\nnew(storage) Foo;"), [])

    def test_nothrow_new_is_reported(self):
        self.assertEqual(len(problems("auto* p = new (std::nothrow) Foo;")), 1)

    def test_deleted_function_and_operator_declarations_are_allowed(self):
        self.assertEqual(problems("Foo(const Foo&) = delete;\nvoid* operator new(size_t);"), [])
        self.assertEqual(problems("void operator delete(void*);"), [])

    def test_comment_string_and_identifier_are_not_reported(self):
        self.assertEqual(problems('// new thing\nconst char* s = "delete me";\nint renew = 1;'), [])
        self.assertEqual(problems("int freed = 0;\nint free_count = 0;"), [])

    def test_heap_init_marker_exempts_its_line(self):
        self.assertEqual(problems("auto* p = new Foo; // heap-init: root, before tasks"), [])


if __name__ == "__main__":
    unittest.main()
