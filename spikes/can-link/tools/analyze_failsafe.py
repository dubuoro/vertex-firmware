"""Latencies of the fail-safe mode (#26, mode 8) from a raw analyser capture.

Usage: python analyze_failsafe.py capture.bin [rate_hz]
Channels: D0 main marker (GPIO 2), D1 DRIVER_ENABLE (GPIO 8, high is safe), D2 bed gate (GPIO 38,
low is safe), D3 heater mirror (PB3, high is on), D4 toolhead marker (PB9).
Prints every edge of D0..D4 with its time, then the delays that the criteria use. The cycle of the
mode is read from the edges, not from the console, so the event order is checked by eye.
"""
import sys

import numpy as np

path = sys.argv[1]
rate = float(sys.argv[2]) if len(sys.argv) > 2 else 24e6
NAMES = ["D0 marker(main)", "D1 ENABLE", "D2 gate", "D3 heater", "D4 marker(tool)"]

data = np.memmap(path, dtype=np.uint8, mode="r")
print(f"{len(data)} samples, {len(data) / rate:.3f} s at {rate / 1e6:g} MHz")

edges = []  # (t_us, channel, level)
CHUNK = 1 << 26  # 64 MB, a capture of 1.7 GB does not fit twice in memory
for start in range(0, len(data), CHUNK):
    # one sample of overlap so that an edge on a chunk boundary is seen once
    blk = np.asarray(data[max(start - 1, 0):start + CHUNK])
    off = max(start - 1, 0)
    for ch in range(5):
        bit = ((blk >> ch) & 1).astype(np.int8)
        for i in np.flatnonzero(np.diff(bit)) + 1:
            edges.append(((off + i) / rate * 1e6, ch, int(bit[i])))
edges.sort()
print("initial levels:", {NAMES[c]: int((data[0] >> c) & 1) for c in range(5)})

# D0 also carries the 50 us SYNC pulse before the silence, so print only edges of D1..D4 and the
# D0 edges that are not part of a short pulse train.
for t, ch, lv in edges:
    if ch == 0:
        continue
    print(f"{t / 1e6:10.6f} s  {NAMES[ch]:16s} -> {lv}")

d0 = [(t, lv) for t, ch, lv in edges if ch == 0]
long_hi = []
for (t0, l0), (t1, l1) in zip(d0, d0[1:]):
    if l0 == 1 and t1 - t0 > 200:  # above the 50 us SYNC pulse
        long_hi.append((t0, t1))
print("\nD0 high longer than 200 us (e-stop marks):")
for t0, t1 in long_hi:
    print(f"  rises {t0 / 1e6:.6f} s, high for {(t1 - t0) / 1e3:.3f} ms")


def after(t, ch, lv, window_us):
    for te, c, l in edges:
        if c == ch and l == lv and t <= te <= t + window_us:
            return te
    return None


print("\nDelays from each D0 e-stop rise:")
for t0, _ in long_hi:
    for ch, lv, label in ((1, 1, "ENABLE high"), (2, 0, "gate low"), (3, 0, "heater low")):
        te = after(t0 - 50, ch, lv, 50_000)
        print(f"  {t0 / 1e6:.6f} s  {label:12s}: " + (f"{(te - t0) / 1e3:+.3f} ms" if te else "none within 50 ms"))

print("\nDelays from each D4 rise (toolhead decision) to D3 low and to D0/D1/D2:")
for t, ch, lv in edges:
    if ch == 4 and lv == 1:
        r = []
        for c, l, label in ((3, 0, "heater low"), (0, 1, "D0 rise"), (1, 1, "ENABLE high"), (2, 0, "gate low")):
            te = after(t - 50, c, l, 50_000)
            r.append(f"{label} " + (f"{(te - t) / 1e3:+.3f} ms" if te else "none"))
        print(f"  {t / 1e6:.6f} s: " + ", ".join(r))

print("\nSilence: last 50 us D0 pulse before a heater cut that no D0 e-stop mark explains")
pulses = [t0 for (t0, l0), (t1, l1) in zip(d0, d0[1:]) if l0 == 1 and t1 - t0 < 200]
for te, c, l in edges:
    # the toolhead's own e-stop also drops D3 but is followed by D0/D1/D2 within 1 ms; a cut that
    # follows a lone short pulse by about the timeout is the silence case
    if c == 3 and l == 0 and not any(abs(t0 - te) < 50_000 for t0, _ in long_hi):
        prev = [p for p in pulses if p < te]
        follows = any(cc == 1 and l2 == 1 and 0 <= t2 - te < 1_000 for t2, cc, l2 in edges)
        if prev and not follows:
            print(f"  heater low at {te / 1e6:.6f} s, {(te - prev[-1]) / 1e3:.3f} ms after the last 50 us pulse")
