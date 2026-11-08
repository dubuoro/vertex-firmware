"""Summarise an experiment 1 capture (see capture.py for the channel map).

Usage: python analyze_exp1.py <capture.bin> [rate_hz]
Prints text only; the raw file is never copied anywhere.
"""
import sys

import numpy as np

RATES = [10_000_000, 5_000_000, 4_000_000, 2_500_000, 2_000_000, 1_000_000, 500_000]
PERIOD_US = [100, 200, 400]
AXES = "XYZ"
STEP_CH, DIR_CH = [0, 2, 4], [1, 3, 5]  # analyser channel of each axis (see capture.py)
STEP_MASK = 0b010101

path = sys.argv[1]
fs = float(sys.argv[2]) if len(sys.argv) > 2 else 24e6
d = np.memmap(path, dtype=np.uint8, mode="r")
n = len(d)
print(f"{path}: {n} samples, {n / fs:.2f} s at {fs / 1e6:g} MHz (1 sample = {1e9 / fs:.1f} ns)")


def edges(bit, lo=0, hi=None):
    """Sample indices of rising and falling edges of one lane in [lo, hi)."""
    hi = n if hi is None else hi
    x = ((d[lo:hi] >> bit) & 1).astype(np.int8)
    dx = np.diff(x)
    return np.nonzero(dx == 1)[0] + 1 + lo, np.nonzero(dx == -1)[0] + 1 + lo


def us(samples):
    return samples * 1e6 / fs


# ---- marker structure -------------------------------------------------------------------
rise, fall = edges(7)
if len(rise) == 0 or len(fall) == 0:
    sys.exit("no marker activity: channel D7 not wired, or the board was not reset during capture")
if fall[0] < rise[0]:
    fall = fall[1:]
runs = [(r, f) for r, f in zip(rise, fall)]
long_all = [(r, f) for r, f in runs if us(f - r) > 1000]
# A capture can hold the tail of an earlier run (the board resets when flashed or when the
# console opens). Only the last complete run is analysed: its sweep is the last len(RATES)
# long runs, and its idle cases are the bursts after the first of those.
long_runs = long_all[-len(RATES):]
first = long_runs[0][0]
short_runs = [(r, f) for r, f in runs if us(f - r) <= 1000 and r > first]
print(f"marker: {len(long_all)} long high runs in the file, using the last {len(long_runs)}")

print("\nper channel, whole capture: transitions and fraction of time high")
for ch in range(8):
    x = ((d >> ch) & 1).astype(np.int8)
    print(f"  D{ch}: {int(np.count_nonzero(np.diff(x)))} transitions, high {x.mean() * 100:.1f}%")

# ---- rate sweep -------------------------------------------------------------------------
print("\n== rate sweep ==")
for i, (r, f) in enumerate(long_runs[: len(RATES)]):
    hi = min(n, f + int(fs * 0.001))
    seg = d[r:hi]
    print(f"\n{RATES[i] / 1e6:g} MHz  (marker {us(f - r) / 1000:.2f} ms)")
    dirs = sum(((seg >> c) & 1) << i for i, c in enumerate(DIR_CH))
    mid = dirs[len(dirs) // 2]
    print(f"  DIR (ZYX) during the stream {int(mid):03b} (expect 101); {np.count_nonzero(dirs == mid) * 100 // len(dirs)}% of the window")
    for a in range(3):
        rr, ff = edges(STEP_CH[a], r, hi)
        if len(ff) and len(rr) and ff[0] < rr[0]:
            ff = ff[1:]
        k = min(len(rr), len(ff))
        if k == 0:
            print(f"  STEP {AXES[a]}: no pulses")
            continue
        w = us(ff[:k] - rr[:k]) * 1000  # ns
        p = us(np.diff(rr)) if len(rr) > 1 else np.array([0.0])
        print(f"  STEP {AXES[a]}: {len(rr)} pulses  width ns min {w.min():.0f} mean {w.mean():.0f}"
              f" max {w.max():.0f}  period us min {p.min():.3f} mean {p.mean():.3f}"
              f" max {p.max():.3f} (nominal {PERIOD_US[a]})")

# ---- idle cases -------------------------------------------------------------------------
print("\n== idle cases ==")
bursts, cur = [], []
for r, f in short_runs:
    if cur and us(r - cur[-1][1]) > 100:
        bursts.append(cur)
        cur = []
    cur.append((r, f))
if cur:
    bursts.append(cur)


def lanes(i):
    v = int(d[min(i, n - 1)])
    st = sum(((v >> c) & 1) << k for k, c in enumerate(STEP_CH))
    di = sum(((v >> c) & 1) << k for k, c in enumerate(DIR_CH))
    return f"{st:03b}|{di:03b}"  # STEP ZYX|DIR ZYX, as bits (Z..X)


for k, b in enumerate(bursts):
    case, t0 = len(b), b[-1][1]
    end = min(n, t0 + int(fs * 0.8))
    if k + 1 < len(bursts):
        end = min(end, bursts[k + 1][0][0])  # stop at the next case's first marker pulse
    print(f"\ncase {case}: starts at {t0 / fs:.3f} s")
    for label, off in (("+10 ms", 0.010), ("+310 ms", 0.310), ("+330 ms", 0.330),
                       ("+600 ms", 0.600)):
        print(f"  {label:8} STEP|DIR (ZYX) {lanes(t0 + int(fs * off))}")
    steps = (d[t0:end] & STEP_MASK) != 0
    last_high = int(np.count_nonzero(steps[-int(fs * 0.1):]))
    print(f"  samples with a STEP high in the last 100 ms: {last_high}")
    for a in range(3):
        rr, ff = edges(STEP_CH[a], t0, end)
        for r_, f_ in zip(rr, ff[-len(rr):] if len(ff) >= len(rr) else ff):
            print(f"  STEP {AXES[a]} pulse at +{us(r_ - t0) / 1000:.3f} ms, {us(f_ - r_) * 1000:.0f} ns")
    dr = [(c, edges(c, t0, end)) for c in DIR_CH]
    for a, (c, (rr, ff)) in enumerate(dr):
        if len(rr) or len(ff):
            print(f"  DIR {AXES[a]} edges: rising {[round(float(us(x - t0)) / 1000, 3) for x in rr]} ms,"
                  f" falling {[round(float(us(x - t0)) / 1000, 3) for x in ff]} ms")
