"""Load every file of the packed Mainsail from the board, as a browser would (#27).

Usage: python load_www.py <board_ip> <www.bin> [rounds] [threads]
Reads the index of the image written by pack_www.py, asks the board for every path with Accept-Encoding: gzip on
persistent connections (default 4 threads, the way a browser opens a few at a time), checks the CRC-32 of each
answer against the image, and prints per round the time, the bytes, the rate, the slowest file and the errors.
"""
import http.client
import struct
import sys
import threading
import time
import zlib

host, image_path = sys.argv[1], sys.argv[2]
rounds = int(sys.argv[3]) if len(sys.argv) > 3 else 3
threads = int(sys.argv[4]) if len(sys.argv) > 4 else 4

image = open(image_path, "rb").read()
magic, version, count, data_start = struct.unpack_from("<4sIII", image, 0)
assert magic == b"VWWW" and version == 1
entries = []
for i in range(count):
    path, ctype, off, size, raw, crc = struct.unpack_from("<84s28sIIII", image, 16 + 128 * i)
    entries.append((path.split(b"\0")[0].decode(), size, crc))


def worker(work, results, lock):
    conn = http.client.HTTPConnection(host, 80, timeout=30)
    while True:
        with lock:
            if not work:
                break
            path, size, crc = work.pop()
        t0 = time.time()
        try:
            conn.request("GET", path, headers={"Accept-Encoding": "gzip"})
            r = conn.getresponse()
            body = r.read()
            ok = r.status == 200 and len(body) == size and (zlib.crc32(body) & 0xFFFFFFFF) == crc
            err = "" if ok else f"status {r.status}, {len(body)} of {size} B"
        except Exception as e:  # a dropped connection: open a new one and count it
            body, ok, err = b"", False, type(e).__name__
            conn.close()
            conn = http.client.HTTPConnection(host, 80, timeout=30)
        with lock:
            results.append((time.time() - t0, path, len(body), ok, err))
    conn.close()


for rd in range(rounds):
    work = list(entries)
    results = []
    lock = threading.Lock()
    t0 = time.time()
    pool = [threading.Thread(target=worker, args=(work, results, lock)) for _ in range(threads)]
    for t in pool:
        t.start()
    for t in pool:
        t.join()
    total = time.time() - t0
    nbytes = sum(r[2] for r in results)
    bad = [r for r in results if not r[3]]
    slow = max(results, key=lambda r: r[0])
    print(f"round {rd + 1}: {len(results)} files, {nbytes} B in {total:.2f} s ({nbytes / total / 1024:.0f} KB/s), "
          f"slowest {slow[1]} {slow[0] * 1e3:.0f} ms, failed {len(bad)}")
    for r in bad[:5]:
        print("   failed:", r[1], r[4])
