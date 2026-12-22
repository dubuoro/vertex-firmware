import gzip
import io
import json
import pathlib
import struct
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

import pack_www  # noqa: E402

FILES = {"index.html": b"<html>", "assets/a.js": b"x" * 100, "config.json": b'{"port": null, "defaultMode": "dark"}'}


def entries(image):
    magic, version, count, start = struct.unpack_from("<4sIII", image, 0)
    assert (magic, version) == (b"VWWW", 1) and start == 16 + 128 * count
    found = {}
    for i in range(count):
        path, kind, offset, size, raw, _ = struct.unpack_from("<84s28sIIII", image, 16 + 128 * i)
        data = gzip.decompress(image[offset:offset + size])
        assert offset % 4 == 0 and len(data) == raw
        found[path.rstrip(b"\0").decode()] = (kind.rstrip(b"\0").decode(), data)
    return found


class PackWww(unittest.TestCase):
    def test_every_file_is_in_the_index_with_its_type_and_data(self):
        found = entries(pack_www.pack(FILES))
        self.assertEqual(found["/index.html"], ("text/html", b"<html>"))
        self.assertEqual(found["/assets/a.js"], ("text/javascript", b"x" * 100))

    def test_the_interface_is_pointed_at_the_port_of_the_api(self):
        config = json.loads(entries(pack_www.pack(FILES))["/config.json"][1])
        self.assertEqual(config, {"port": 7125, "defaultMode": "dark"})

    def test_an_image_larger_than_the_partition_is_refused(self):
        big = {"config.json": b"{}", "a.bin": bytes(range(256)) * 16}
        with self.assertRaises(ValueError):
            pack_www.pack(big, limit=300)

    def test_a_path_too_long_for_an_entry_is_refused(self):
        with self.assertRaises(ValueError):
            pack_www.pack({"config.json": b"{}", "a" * 83: b""})

    def test_a_release_zip_and_a_directory_read_the_same(self):
        with tempfile.TemporaryDirectory() as folder:
            root = pathlib.Path(folder)
            archive = io.BytesIO()
            with zipfile.ZipFile(archive, "w") as z:
                z.writestr("assets/", b"")
                for name, data in FILES.items():
                    z.writestr(name, data)
                    (root / "files" / name).parent.mkdir(parents=True, exist_ok=True)
                    (root / "files" / name).write_bytes(data)
            (root / "release.zip").write_bytes(archive.getvalue())
            self.assertEqual(pack_www.read(root / "release.zip"), FILES)
            self.assertEqual(pack_www.read(root / "files"), FILES)


if __name__ == "__main__":
    unittest.main()
