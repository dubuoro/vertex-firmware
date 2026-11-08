"""Count and gap analysis of an experiment 3 capture (see capture.py for the channel map).

Usage: python analyze_exp3.py <capture.bin> <rate_hz> <plan>
plan: short | soak | stress   (mirrors PLAN in src/exp3/main.cpp; accuracy runs use
analyze_exp2.py with the 'acc' plan)

Streams the file in chunks, so a 30-minute capture at 2 MHz (3.6 GB) needs little memory. For
each marker-high phase it counts the rising edges of every STEP line and measures the gap
between consecutive edges, which is how a missing or extra step shows up even at a sample
rate too low to judge the 2 us width. Prints text only.
"""
import sys

import numpy as np

STEP_CH, DIR_CH, EN_CH, MARKER_CH = [0, 2, 4], [1, 3, 5], 6, 7
AXES = "XYZ"
R = 40_000
PLANS = {  # (name, steps/s of every axis, seconds)
    "short": [("R, network", R, 20), ("R + PSRAM", R, 20), ("stress + PSRAM", 2 * R, 20),
              ("R + PSRAM + NVS writes", R, 20)],
    "soak": [("soak R", R, None)],
    "stress": [("soak 2R", 2 * R, None)],
}

path, fs, plan = sys.argv[1], float(sys.argv[2]), sys.argv[3]
seconds_arg = int(sys.argv[4]) if len(sys.argv) > 4 else None
CHUNK = 1 << 26
n = len(np.memmap(path, dtype=np.uint8, mode="r"))
print(f"{path}: {n} samples, {n / fs:.1f} s at {fs / 1e6:g} MHz")


def chunks(lo, hi):
    with open(path, "rb") as f:
        f.seek(lo)
        pos = lo
        while pos < hi:
            k = min(CHUNK, hi - pos)
            yield pos, np.frombuffer(f.read(k), dtype=np.uint8)
            pos += k


# Marker runs, found in a streaming pass.
rises, falls, prev = [], [], 0
for pos, c in chunks(0, n):
    m = (c >> MARKER_CH) & 1
    d = np.diff(np.concatenate(([prev], m.astype(np.int8))))
    rises += list(np.nonzero(d == 1)[0] + pos)
    falls += list(np.nonzero(d == -1)[0] + pos)
    prev = int(m[-1])
if falls and rises and falls[0] < rises[0]:
    falls = falls[1:]
runs = [(r, f) for r, f in zip(rises, falls) if (f - r) / fs > 1.0]
spec = PLANS[plan]
print(f"marker: {len(runs)} phases of more than 1 s, plan '{plan}' expects {len(spec)}")
runs = runs[-len(spec):]

for (name, v, secs), (r, f) in zip(spec, runs):
    secs = secs if secs is not None else seconds_arg
    nominal = fs / v  # samples between steps
    expected = v * secs if secs else None
    print(f"\n{name}: {(f - r) / fs:.2f} s with the marker high, {v} steps/s per axis")
    for a, ch in enumerate(STEP_CH):
        count, last_edge, prev_bit = 0, None, 0
        dmin, dmax, short, long_, widths_max = 10**18, 0, 0, 0, 0
        first = []
        for pos, c in chunks(max(0, r - int(fs * 0.01)), min(n, f + int(fs * 0.05))):
            b = ((c >> ch) & 1).astype(np.int8)
            d = np.diff(np.concatenate(([prev_bit], b)))
            prev_bit = int(b[-1])
            e = np.nonzero(d == 1)[0] + pos
            if len(e) == 0:
                continue
            count += len(e)
            gaps = np.diff(np.concatenate((([last_edge] if last_edge is not None else []), e)))
            last_edge = int(e[-1])
            if len(gaps):
                dmin, dmax = min(dmin, int(gaps.min())), max(dmax, int(gaps.max()))
                bad_short = np.nonzero(gaps < 0.5 * nominal)[0]
                bad_long = np.nonzero(gaps > 1.5 * nominal)[0]
                short += len(bad_short)
                long_ += len(bad_long)
                if len(first) < 5:
                    first += [int(e[i] / fs * 1000) for i in list(bad_long[:2]) + list(bad_short[:2])]
        status = "" if expected is None else ("  ok" if count == expected else
                                              f"  MISMATCH (expected {expected})")
        print(f"  STEP {AXES[a]}: {count} edges{status}; gap samples min {dmin} max {dmax}"
              f" (nominal {nominal:.1f}); gaps over 1.5x: {long_}, under 0.5x: {short}"
              + (f"; first at ms {first}" if first else ""))
    for name_, chs in (("DIR", DIR_CH), ("ENABLE", [EN_CH])):
        tr = 0
        for ch in chs:
            prev_bit = None
            for pos, c in chunks(max(0, r), f):
                b = ((c >> ch) & 1).astype(np.int8)
                if prev_bit is not None:
                    tr += int(b[0] != prev_bit)
                tr += int(np.count_nonzero(np.diff(b)))
                prev_bit = int(b[-1])
        print(f"  {name_} transitions during the phase: {tr}")
