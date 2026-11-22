"""Homing trigger of #32 (part D of experiment 4): the last STEP edge after each trigger edge, from a raw capture.

Usage: python analyze_trigger.py capture.bin [rate_hz]
Channels: D0 marker (GPIO 2, wired to GPIO 11 = X_MIN: its rising edge is the trigger), D5 STEP X (GPIO 15),
D6 STEP Y (GPIO 6), D7 STEP Z (GPIO 4). A trigger is a rise of D0 that stays high for more than 2 ms (the abort marker
is 3 ms; the group id bursts are 20 us pulses and the restart marker is 1 ms). For each one the script prints the time of
the last STEP edge (any axis, rising or falling) within 500 us after it and the STEP pulses that began after it.
The raw capture is read in blocks.
"""
import sys

import numpy as np

path = sys.argv[1]
rate = float(sys.argv[2]) if len(sys.argv) > 2 else 12e6
data = np.memmap(path, dtype=np.uint8, mode="r")
n = len(data) - len(data) % int(rate)

CHUNK = 1 << 26
d0_rises = []
d0_falls = []
step_edges = []  # (sample index) of every edge of D5..D7
for start in range(0, n, CHUNK):
    off = max(start - 1, 0)
    blk = np.asarray(data[off:min(start + CHUNK, n)])
    b0 = (blk & 1).astype(np.int8)
    d = np.diff(b0)
    d0_rises.extend((off + np.flatnonzero(d == 1) + 1).tolist())
    d0_falls.extend((off + np.flatnonzero(d == -1) + 1).tolist())
    for ch in (5, 6, 7):
        bit = ((blk >> ch) & 1).astype(np.int8)
        step_edges.extend((off + np.flatnonzero(np.diff(bit)) + 1).tolist())
step_edges = np.array(sorted(set(step_edges)))

triggers = []
for r in d0_rises:
    f = next((x for x in d0_falls if x > r), None)
    if f is not None and (f - r) / rate > 2e-3:
        triggers.append(r)
print(f"{n / rate:.3f} s at {rate / 1e6:g} MHz; {len(d0_rises)} rises of D0, {len(triggers)} triggers (high for more than 2 ms)")

lat = []
pulses_after = 0
for t in triggers:
    win = step_edges[(step_edges >= t) & (step_edges <= t + 0.0005 * rate)]
    last = (win.max() - t) / rate * 1e6 if len(win) else 0.0
    lat.append(last)
    # rising edges of STEP after the trigger (a pulse that began after it)
    for ch in (5, 6, 7):
        bit = ((np.asarray(data[t:int(t + 0.0005 * rate) + 1]) >> ch) & 1).astype(np.int8)
        pulses_after += int(np.sum(np.diff(bit) == 1))
lat = np.array(lat)
if len(lat):
    print(f"last STEP edge after the trigger edge: min {lat.min():.2f} us, mean {lat.mean():.2f} us, max {lat.max():.2f} us "
          f"(resolution {1e6 / rate:.3f} us); STEP pulses that began after the trigger: {pulses_after}")
    print("per trigger (us):", " ".join(f"{x:.1f}" for x in lat))
