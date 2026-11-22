"""Tests for the build identifier."""

import tempfile
import unittest
from pathlib import Path

import build_id


def tree(files):
    """A temporary repository holding `files` ({relative path: bytes}); returns its root."""
    root = Path(tempfile.mkdtemp())
    for name, content in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    return root


BASE = {
    "lib/core/a.hpp": b"int a;\n",
    "targets/esp32s3/main.cpp": b"int main();\n",
    "targets/host/main.cpp": b"int host;\n",
    "platformio.ini": b"[env]\n",
    "docs/x.md": b"text\n",
    "test/t.cpp": b"test\n",
    "tools/check_all.py": b"x\n",
}


class BuildId(unittest.TestCase):
    def test_the_same_sources_give_the_same_value_and_it_is_never_zero(self):
        a = build_id.build_id(tree(BASE))
        b = build_id.build_id(tree(BASE))
        self.assertEqual(a, b)
        self.assertNotEqual(a, 0)
        self.assertLess(a, 2**32)

    def test_a_change_in_the_firmware_changes_it(self):
        base = build_id.build_id(tree(BASE))
        for name in ("lib/core/a.hpp", "targets/esp32s3/main.cpp", "platformio.ini"):
            changed = dict(BASE, **{name: b"changed\n"})
            self.assertNotEqual(build_id.build_id(tree(changed)), base, name)

    def test_a_new_firmware_file_changes_it(self):
        base = build_id.build_id(tree(BASE))
        self.assertNotEqual(build_id.build_id(tree(dict(BASE, **{"lib/core/b.hpp": b""}))), base)

    def test_a_flag_script_changes_it_and_another_tool_does_not(self):
        base = build_id.build_id(tree(BASE))
        flags = dict(BASE, **{"tools/pio_warnings.py": b"x\n"})
        self.assertNotEqual(build_id.build_id(tree(flags)), base)
        other = dict(BASE, **{"tools/check_all.py": b"changed\n"})
        self.assertEqual(build_id.build_id(tree(other)), base)

    def test_documents_tests_tools_and_the_host_target_do_not_change_it(self):
        base = build_id.build_id(tree(BASE))
        for name in ("docs/x.md", "test/t.cpp", "targets/host/main.cpp", "spikes/s/x.cpp"):
            changed = dict(BASE, **{name: b"changed\n"})
            self.assertEqual(build_id.build_id(tree(changed)), base, name)

    def test_line_endings_do_not_change_it(self):
        crlf = dict(BASE, **{"lib/core/a.hpp": b"int a;\r\n"})
        self.assertEqual(build_id.build_id(tree(crlf)), build_id.build_id(tree(BASE)))

    def test_the_path_is_part_of_it(self):
        moved = dict(BASE)
        moved["lib/core/z.hpp"] = moved.pop("lib/core/a.hpp")
        self.assertNotEqual(build_id.build_id(tree(moved)), build_id.build_id(tree(BASE)))


if __name__ == "__main__":
    unittest.main()
