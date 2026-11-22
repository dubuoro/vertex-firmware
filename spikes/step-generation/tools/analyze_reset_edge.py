"""STEP edges around the reset that ends a hang (exp3_hang, #26), from a raw capture.

Usage: python analyze_reset_edge.py capture.bin [rate_hz] [window_ms]
Channels: D0 marker (GPIO 2), D5 STEP X (GPIO 15), D6 STEP Y (GPIO 6), D7 STEP Z (GPIO 4).
The reset is the first rise of D0 after the marker's first fall (the boot code moves the pad). Prints, for each STEP
channel, its level at the reset and every edge from 5 ms before the reset to `window_ms` after it (default 60), with
the width of each pulse, and the same for the marker. The raw capture is read in blocks.
"""
import sys

import numpy as np

path = sys.argv[1]
rate = float(sys.argv[2]) if len(sys.argv) > 2 else 24e6
window_ms = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
data = np.memmap(path, dtype=np.uint8, mode="r")
n = len(data) - len(data) % int(rate)

# the marker's first fall and the first rise after it
CHUNK = 1 << 26
fall = None
reset = None
for start in range(0, n, CHUNK):
    blk = np.asarray(data[max(start - 1, 0):min(start + CHUNK, n)])
    off = max(start - 1, 0)
    d0 = (blk & 1).astype(np.int8)
    d = np.diff(d0)
    if fall is None:
        f = np.flatnonzero(d == -1)
        if len(f):
            fall = off + f[0] + 1
            d = d[f[0] + 1:]
            off = off + f[0] + 1
    if fall is not None and reset is None:
        r = np.flatnonzero(d == 1)
        if len(r):
            reset = off + r[0] + 1
            break
if fall is None or reset is None:
    print("no marker fall followed by a rise: no reset in this capture")
    sys.exit(1)
print(f"marker falls at {fall / rate:.6f} s; reset (first rise of the marker after it) at {reset / rate:.6f} s, "
      f"{(reset - fall) / rate * 1e3:.3f} ms later")

lo = max(int(reset - 0.005 * rate), 0)
hi = min(int(reset + window_ms * 1e-3 * rate), n)
blk = np.asarray(data[lo:hi])
for ch, name in ((5, "STEP X"), (6, "STEP Y"), (7, "STEP Z"), (0, "marker")):
    bit = ((blk >> ch) & 1).astype(np.int8)
    idx = np.flatnonzero(np.diff(bit)) + 1
    print(f"\n{name} (D{ch}): level at the reset {int(bit[reset - lo])}, {len(idx)} edges in [-5, +{window_ms:g}] ms")
    prev = None
    for i in idx:
        t_ms = (lo + i - reset) / rate * 1e3
        level = int(bit[i])
        extra = f", pulse width {(i - prev) / rate * 1e6:.3f} us" if prev is not None and level == 0 else ""
        print(f"  {t_ms:+9.4f} ms -> {level}{extra}")
        prev = i
    if len(idx) == 0:
        print("  none")
