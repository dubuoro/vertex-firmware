"""Pack the files of the web interface into the image of the `www` partition (ADR 0011).

python tools/pack_www.py <release zip or directory> <image>

Every file is gzipped on its own and served as it is. The image is little-endian: a header of 16 bytes
(magic "VWWW", version 1, entry count, start of the data), entries of 128 bytes (path 84, content type 28,
offset, size, raw size, CRC-32 of the gzipped data), then the data, each file aligned to 4 bytes.
The offsets are from the start of the image. lib/web/Files reads it.
"""
import gzip
import json
import pathlib
import struct
import sys
import zipfile
import zlib

API_PORT = 7125
PARTITION = 0x400000  # `www` in partitions.csv
ENTRY = struct.Struct("<84s28sIIII")
TYPES = {
    ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json",
    ".svg": "image/svg+xml", ".png": "image/png", ".jpg": "image/jpeg", ".ico": "image/x-icon",
    ".woff2": "font/woff2", ".woff": "font/woff", ".ttf": "font/ttf", ".txt": "text/plain",
    ".webmanifest": "application/manifest+json",
}


def read(source):
    """The files of a release zip or of a directory, by their path from its root."""
    source = pathlib.Path(source)
    if source.is_dir():
        return {p.relative_to(source).as_posix(): p.read_bytes() for p in sorted(source.rglob("*")) if p.is_file()}
    with zipfile.ZipFile(source) as z:
        return {i.filename: z.read(i) for i in z.infolist() if not i.is_dir()}


def pack(files, limit=PARTITION):
    # The interface is served on port 80 and would look for the API there.
    config = json.loads(files["config.json"])
    config["port"] = API_PORT
    files = dict(files, **{"config.json": json.dumps(config).encode()})
    start = 16 + ENTRY.size * len(files)
    index, data = bytearray(), bytearray()
    for name, raw in sorted(files.items()):
        path = ("/" + name).encode()
        if len(path) >= 84:
            raise ValueError(f"path too long for an entry: {name}")
        packed = gzip.compress(raw, 9, mtime=0)
        data += bytes(-(start + len(data)) % 4)
        kind = TYPES.get(pathlib.PurePosixPath(name).suffix.lower(), "application/octet-stream")
        index += ENTRY.pack(path, kind.encode(), start + len(data), len(packed), len(raw), zlib.crc32(packed))
        data += packed
    image = struct.pack("<4sIII", b"VWWW", 1, len(files), start) + index + data
    if len(image) > limit:
        raise ValueError(f"the image has {len(image)} bytes and the partition {limit}")
    return bytes(image)


def main(argv):
    if len(argv) != 2:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    files = read(argv[0])
    image = pack(files)
    pathlib.Path(argv[1]).write_bytes(image)
    print(f"{len(files)} files, image {len(image)} bytes, {100 * len(image) // PARTITION}% of the partition")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
