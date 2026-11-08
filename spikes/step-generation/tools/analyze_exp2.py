"""Edge accuracy of experiment 2 (see capture.py for the channel map).

Usage: python analyze_exp2.py <capture.bin> [rate_hz]

The ideal step times are recomputed here in double precision from the same parameters the
firmware uses (src/exp2/main.cpp) and compared with the edges the analyser saw. A line is fitted
first (offset and scale): the offset is the stream start latency, and the scale absorbs the
difference between the analyser's clock and the ESP's, which a single analyser cannot
separate. What is left is the error that matters for the 1 us criterion.
"""
import sys

import numpy as np

CLOCKS = [1_000_000, 2_000_000, 4_000_000]
MOVES = [(False, 40_000), (False, 80_000), (True, 40_000), (True, 80_000)]  # (trapezoid, X speed)
SCALE_PCT = [100, 80, 60]
START_S = 0.02
STEP_CH = [0, 2, 4]
AXES = "XYZ"

path = sys.argv[1]
fs = float(sys.argv[2]) if len(sys.argv) > 2 else 24e6
if len(sys.argv) > 3 and sys.argv[3] == "acc":
    # Experiment 3, plan 2: a 5 s constant warm-up (skipped), then three trapezoids at 2 MHz.
    CLOCKS, MOVES, SKIP_FIRST = [2_000_000], [(True, 40_000)] * 3, True
else:
    SKIP_FIRST = False
d = np.memmap(path, dtype=np.uint8, mode="r")
n = len(d)
print(f"{path}: {n} samples, {n / fs:.2f} s at {fs / 1e6:g} MHz")


def ideal(trap, v):
    """Step times in seconds from the move's zero, double precision."""
    if not trap:
        j = np.arange(1, v + 1, dtype=np.float64)
        return j / v
    na = v // 4
    ja = np.arange(1, na + 1, dtype=np.float64)
    jc = np.arange(1, v + 1, dtype=np.float64)
    dd = np.arange(1, na + 1, dtype=np.float64)
    return np.concatenate([np.sqrt(ja / v), 0.5 + jc / v, 2.0 - np.sqrt((na - dd) / v)])


def edges(bit, lo, hi):
    x = ((d[lo:hi] >> bit) & 1).astype(np.int8)
    dx = np.diff(x)
    return np.nonzero(dx == 1)[0] + 1 + lo, np.nonzero(dx == -1)[0] + 1 + lo


m_rise = np.nonzero(np.diff(((d >> 7) & 1).astype(np.int8)) == 1)[0] + 1
m_fall = np.nonzero(np.diff(((d >> 7) & 1).astype(np.int8)) == -1)[0] + 1
if len(m_fall) and len(m_rise) and m_fall[0] < m_rise[0]:
    m_fall = m_fall[1:]
runs = [(r, f) for r, f in zip(m_rise, m_fall) if (f - r) / fs > 0.05]
total = len(CLOCKS) * len(MOVES)
print(f"marker: {len(runs)} runs of more than 50 ms, expecting {total}; using the last {total}")
if SKIP_FIRST:
    runs = runs[-(total + 1):][1:]
else:
    runs = runs[-total:]

idx = 0
for clock in CLOCKS:
    for trap, speed in MOVES:
        r, f = runs[idx]
        idx += 1
        title = f"RUN {idx - 1}: {clock / 1e6:g} MHz, {'trapezoid' if trap else 'constant'}, X {speed}"
        lo, hi = r - int(fs * 0.001), min(n, f + int(fs * 0.002))
        xs, ys, per_axis, widths = [], [], [], []
        ok = True
        notes = []
        for a in range(3):
            v = speed * SCALE_PCT[a] // 100
            t_ideal = START_S + ideal(trap, v)
            rr, ff = edges(STEP_CH[a], lo, hi)
            if len(ff) and len(rr) and ff[0] < rr[0]:
                ff = ff[1:]
            if len(rr) != len(t_ideal):
                notes.append(f"{AXES[a]}: {len(rr)} edges, expected {len(t_ideal)}")
                ok = False
                continue
            xs.append(t_ideal)
            ys.append((rr - r) / fs)
            per_axis.append(a)
            k = min(len(rr), len(ff))
            widths.append(((ff[:k] - rr[:k]) / fs) * 1e9)
        if not ok:
            print(f"\n{title}\n  EDGE COUNT MISMATCH: " + "; ".join(notes))
            continue
        x = np.concatenate(xs)
        y = np.concatenate(ys)
        b, a0 = np.polyfit(x, y, 1)
        res = (y - (a0 + b * x)) * 1e6  # us
        print(f"\n{title}")
        print(f"  edges {len(x)}  start latency {a0 * 1e6:.1f} us  scale {(b - 1) * 1e6:+.0f} ppm")
        print(f"  error after the fit (us): max {np.abs(res).max():.3f}  rms {res.std():.3f}"
              f"  min {res.min():+.3f}  max {res.max():+.3f}  (1 sample = {1e6 / fs:.3f} us)")
        off = 0
        for ax, xa in zip(per_axis, xs):
            ra = res[off:off + len(xa)]
            off += len(xa)
            w = widths[per_axis.index(ax)]
            print(f"  {AXES[ax]}: {len(xa)} edges, error max {np.abs(ra).max():.3f} us,"
                  f" width ns min {w.min():.0f} mean {w.mean():.0f} max {w.max():.0f}")
