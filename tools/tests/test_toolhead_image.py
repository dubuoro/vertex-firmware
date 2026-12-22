"""Tests for the toolhead image that the main board carries."""

import tempfile
import unittest
from pathlib import Path

import toolhead_image


def built(data=b"\x00\x40\x00\x20\xc1\x28\x00\x08\xff", identifier=0x1234ABCD):
    """A build directory of the toolhead with an image and the identifier beside it."""
    root = Path(tempfile.mkdtemp())
    if data is not None:
        (root / "firmware.bin").write_bytes(data)
    if identifier is not None:
        toolhead_image.write_identifier(root, identifier)
    return root


class ToolheadImage(unittest.TestCase):
    def test_the_header_holds_every_byte_of_the_image(self):
        text = toolhead_image.header(built(), 0x1234ABCD)
        self.assertIn("0x00, 0x40, 0x00, 0x20, 0xC1, 0x28, 0x00, 0x08, 0xFF", text)
        self.assertIn("VERTEX_TOOLHEAD_IMAGE[]", text)

    def test_an_image_of_other_sources_is_refused(self):
        with self.assertRaisesRegex(toolhead_image.Stale, "build the toolhead"):
            toolhead_image.header(built(identifier=1), 2)

    def test_a_missing_image_or_identifier_is_refused(self):
        for root in (built(data=None), built(identifier=None)):
            with self.assertRaisesRegex(toolhead_image.Stale, "build the toolhead"):
                toolhead_image.header(root, 0x1234ABCD)


if __name__ == "__main__":
    unittest.main()
