"""Pack the Mainsail files into the image of the `www` partition (#27).

Usage: python pack_www.py <www_dir> <out.bin>
Every file is gzipped on its own (level 9) and the board serves it with Content-Encoding: gzip. The image is
little-endian: a header of 16 bytes (magic "VWWW", version 1, entry count, start of the data), the entries of 128
bytes (path 84 bytes, content type 28 bytes, offset, size, raw size, CRC-32 of the gzipped data), then the data, each file
aligned to 4 bytes. The offsets are from the start of the image.
"""
import gzip
import pathlib
import struct
import sys
import zlib

TYPES = {
    ".html": "text/html", ".js": "text/javascript", ".mjs": "text/javascript", ".css": "text/css", ".json": "application/json",
    ".svg": "image/svg+xml", ".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".ico": "image/x-icon",
    ".woff2": "font/woff2", ".woff": "font/woff", ".ttf": "font/ttf", ".webmanifest": "application/manifest+json",
    ".txt": "text/plain", ".map": "application/json", ".gif": "image/gif", ".webp": "image/webp",
}
ENTRY = struct.Struct("<84s28sIIII")  # path, content type, offset, size, raw size, crc32
assert ENTRY.size == 128

www = pathlib.Path(sys.argv[1])
out = pathlib.Path(sys.argv[2])
files = sorted(p for p in www.rglob("*") if p.is_file())
rows = []
data = bytearray()
data_start = 16 + 128 * len(files)
for p in files:
    raw = p.read_bytes()
    gz = gzip.compress(raw, 9, mtime=0)
    rel = "/" + p.relative_to(www).as_posix()
    assert len(rel.encode()) < 84, rel
    ctype = TYPES.get(p.suffix.lower(), "application/octet-stream")
    assert len(ctype) < 28
    while (data_start + len(data)) % 4:
        data.append(0)
    rows.append((rel, ctype, data_start + len(data), len(gz), len(raw), zlib.crc32(gz) & 0xFFFFFFFF))
    data += gz
image = bytearray(struct.pack("<4sIII", b"VWWW", 1, len(files), data_start))
for rel, ctype, off, size, raw_size, crc in rows:
    image += ENTRY.pack(rel.encode(), ctype.encode(), off, size, raw_size, crc)
image += data
out.write_bytes(image)
print(f"{len(files)} files, {sum(r[4] for r in rows)} bytes raw, {sum(r[3] for r in rows)} bytes gzipped, image {len(image)} bytes")
