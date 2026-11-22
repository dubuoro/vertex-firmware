"""Outputs of the main board around a hang or a reset (exp3_hang, #26), from a raw capture.

Usage: python analyze_hang.py capture.bin [rate_hz]
Channels: D0 marker (GPIO 2, high from the start of the stream, falls at the hang), D1 DRIVER_ENABLE
(GPIO 8, low armed, high safe), D2 the bed gate (GPIO 38), D5 STEP X (GPIO 15).
Prints the edges of D0, D1 and D2 and, for STEP, the first and last rising edge, their count and
the largest gap, then the delays from the marker's fall that the criteria of #26 use.
The raw capture is read in blocks: 70 s at 24 MHz is 1.7 GB.
"""
import sys

import numpy as np

path = sys.argv[1]
rate = float(sys.argv[2]) if len(sys.argv) > 2 else 24e6
data = np.memmap(path, dtype=np.uint8, mode="r")
n = len(data) - len(data) % int(rate)  # capture.py's file ends with a few bytes of padding
print(f"{n} samples, {n / rate:.3f} s at {rate / 1e6:g} MHz")

CHUNK = 1 << 26
ctrl = []  # (t_s, name, level) for D0, D1, D2
step = []  # rising edge times of D5
CH = {0: "D0 marker", 1: "D1 ENABLE", 2: "D2 gate"}
prev = None
for start in range(0, n, CHUNK):
    blk = np.asarray(data[max(start - 1, 0):min(start + CHUNK, n)])
    off = max(start - 1, 0)
    for ch in (0, 1, 2, 5):
        bit = ((blk >> ch) & 1).astype(np.int8)
        d = np.diff(bit)
        if ch == 5:
            step.extend(((off + np.flatnonzero(d == 1) + 1) / rate).tolist())
        else:
            for i in np.flatnonzero(d) + 1:
                ctrl.append(((off + i) / rate, CH[ch], int(bit[i])))
ctrl.sort()
print("levels at the start:", {CH[c]: int((data[0] >> c) & 1) for c in (0, 1, 2)}, "STEP", int((data[0] >> 5) & 1))

# the gate of gate=2 is a 20 Hz PWM: print only the first 6 and the last 3 of its edges
printed = {"D2 gate": 0}
d2 = [e for e in ctrl if e[1] == "D2 gate"]
for t, name, lv in ctrl:
    if name == "D2 gate":
        i = d2.index((t, name, lv))
        if 6 <= i < len(d2) - 3:
            if i == 6:
                print(f"   ... {len(d2) - 9} more edges of the gate ...")
            continue
    print(f"{t:10.6f} s  {name:10s} -> {lv}")

s = np.array(step)
print(f"\nSTEP X: {len(s)} rising edges", end="")
if len(s):
    gaps = np.diff(s)
    print(f", first {s[0]:.6f} s, last {s[-1]:.6f} s, largest gap {gaps.max() * 1e3:.3f} ms at {s[gaps.argmax()]:.6f} s")
else:
    print()

falls = [t for t, nme, lv in ctrl if nme == "D0 marker" and lv == 0]
if falls and len(s):
    m = falls[0]
    print(f"\nFrom the marker's first fall at {m:.6f} s:")
    after = s[s >= m]
    print(f"  last STEP X rising edge: {(s[-1] - m) * 1e3:+.3f} ms")
    if len(after):
        gap_to_end = (s[-1] - m) * 1e3
        print(f"  STEP edges after the marker: {len(after)} (the last at +{gap_to_end:.3f} ms)")
    for name, lv, label in (("D1 ENABLE", 1, "ENABLE high"), ("D2 gate", 0, "gate low")):
        t = [t for t, nme, l in ctrl if nme == name and l == lv and t >= m]
        print(f"  first {label}: " + (f"{(t[0] - m) * 1e3:+.3f} ms" if t else "never"))
    d2after = [t for t, nme, l in ctrl if nme == "D2 gate" and t >= m]
    print(f"  last edge of the gate: " + (f"{(d2after[-1] - m) * 1e3:+.3f} ms" if d2after else "none"))
    print(f"  last control edge of any of D0, D1, D2: {(ctrl[-1][0] - m) * 1e3:+.3f} ms")
