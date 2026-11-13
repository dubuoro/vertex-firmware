"""Tests for the library check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_libraries.py"`.
"""

import unittest

import check_libraries as libraries
from check_layering import LAYER_RANKS


def manifest(name, flags=None):
    return {"name": name, "build": {"flags": list(libraries.LAYER_FLAGS if flags is None else flags)}}


class DirectoryProblems(unittest.TestCase):
    def test_exactly_the_layers_is_clean(self):
        self.assertEqual(libraries.directory_problems(set(LAYER_RANKS)), [])

    def test_an_unknown_directory_is_reported(self):
        problems = libraries.directory_problems(set(LAYER_RANKS) | {"widgets"})
        self.assertEqual(len(problems), 1)
        self.assertIn("widgets", problems[0])

    def test_a_missing_layer_is_reported(self):
        problems = libraries.directory_problems(set(LAYER_RANKS) - {"motion"})
        self.assertEqual(len(problems), 1)
        self.assertIn("motion", problems[0])


class LibraryProblems(unittest.TestCase):
    def test_a_correct_manifest_is_clean(self):
        self.assertEqual(libraries.library_problems("core", manifest("core")), [])

    def test_a_wrong_name_is_reported(self):
        problems = libraries.library_problems("core", manifest("hal"))
        self.assertEqual(len(problems), 1)
        self.assertIn("name", problems[0])

    def test_a_dropped_warning_flag_is_reported(self):
        flags = [f for f in libraries.LAYER_FLAGS if f != "-Wdouble-promotion"]
        problems = libraries.library_problems("core", manifest("core", flags))
        self.assertEqual(len(problems), 1)
        self.assertIn("build.flags", problems[0])

    def test_no_flags_at_all_is_reported(self):
        problems = libraries.library_problems("core", {"name": "core"})
        self.assertEqual(len(problems), 1)

    def test_the_standard_is_spelled_to_survive_idf(self):
        # gnu++17 would be dropped as a duplicate of the language-subset script's flag.
        self.assertIn("-std=c++17", libraries.LAYER_FLAGS)
        self.assertNotIn("-std=gnu++17", libraries.LAYER_FLAGS)


class CmakeProblems(unittest.TestCase):
    FLAGS = " ".join(f for f in libraries.LAYER_FLAGS if f.startswith("-W"))

    def test_the_same_warnings_are_clean(self):
        self.assertEqual(libraries.cmake_problems(f"target_compile_options(x PRIVATE {self.FLAGS})"), [])

    def test_a_genex_wrapped_flag_counts(self):
        text = self.FLAGS.replace("-Wnon-virtual-dtor", "$<$<COMPILE_LANGUAGE:CXX>:-Wnon-virtual-dtor>")
        self.assertEqual(libraries.cmake_problems(text), [])

    def test_a_missing_flag_is_reported(self):
        problems = libraries.cmake_problems(self.FLAGS.replace("-Wnon-virtual-dtor", ""))
        self.assertEqual(problems, ["targets/CMakeLists.txt: missing -Wnon-virtual-dtor"])

    def test_a_comment_naming_a_flag_is_ignored(self):
        self.assertEqual(libraries.cmake_problems(f"# -Wpedantic breaks headers\n{self.FLAGS}"), [])

    def test_linker_and_assembler_options_are_ignored(self):
        self.assertEqual(libraries.cmake_problems(f"{self.FLAGS} -Wl,--gc-sections -Wa,-mtext"), [])

    def test_an_extra_flag_is_reported(self):
        problems = libraries.cmake_problems(self.FLAGS + " -Wpedantic")
        self.assertEqual(problems, ["targets/CMakeLists.txt: -Wpedantic is not in LAYER_FLAGS"])


if __name__ == "__main__":
    unittest.main()
