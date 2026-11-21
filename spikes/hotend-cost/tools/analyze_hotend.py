"""Hotend loop cost, from an analyser capture of toolhead_hotend (issue #21, step 2).

Channels (one byte per sample, bit n = channel Dn, as capture.py of spikes/can-link writes them):
  D0  PB3  mirror of the heater output PB13
  D1  PD3  high from the count being read to the duty being computed: one control iteration
  D2  PB4  rises where the safety compare finds a fault; falls when the count has been good for 1 s
  D3  PB9  high while the integer path is on, low while the float path is                ground to ground

It reports, for each path, the width of an iteration (its cost, with no assumption about cycles), the
duty of the loop and the jitter of its 100 ms period; and for each fault the time from the marker to the
heater output going off. The worst case from an over-temperature to the heater off also includes a
reading that arrives just after a sample (10 ms) and the conversion of the ADC, which no pin shows: the
printed bound adds the first and leaves out the second.

Usage: python analyze_hotend.py capture.bin [rate_hz]
"""
import sys

import numpy as np

path = sys.argv[1]
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
SAMPLE_PERIOD_MS = 10.0
PERIOD_MS = 100.0

a = np.fromfile(path, dtype=np.uint8)
n = len(a)
limit = n - int(0.0001 * rate)  # sigrok leaves spurious transitions in the last samples


def edges(bit):
    x = ((a >> bit) & 1).astype(np.int8)
    d = np.diff(x)
    rise = np.nonzero(d > 0)[0] + 1
    fall = np.nonzero(d < 0)[0] + 1
    return rise[rise < limit], fall[fall < limit], x


def pulses(rise, fall):
    out = []
    j = 0
    for r in rise:
        while j < len(fall) and fall[j] <= r:
            j += 1
        if j < len(fall):
            out.append((r, fall[j]))
    return np.array(out, dtype=np.int64).reshape(-1, 2)


heat_r, heat_f, _ = edges(0)
busy_r, busy_f, _ = edges(1)
mark_r, mark_f, _ = edges(2)
_, _, path_level = edges(3)
it = pulses(busy_r, busy_f)
print(f"{path}: {n / rate:.1f} s at {rate / 1e6:.0f} MHz; iterations {len(it)}, heater edges {len(heat_r)} up {len(heat_f)} down, "
      f"fault markers {len(mark_r)}")
if len(it) < 5:
    print("no control iterations seen: check D1 on PD3 and that the toolhead_hotend image runs")
    sys.exit(1)

on_integer = path_level[it[:, 0]] == 1
for name, sel in (("float path", ~on_integer), ("integer path", on_integer)):
    s = it[sel]
    if len(s) < 2:
        print(f"\n{name}: fewer than two iterations in the capture")
        continue
    w = (s[:, 1] - s[:, 0]) / rate * 1e6
    gaps = np.diff(s[:, 0]) / rate * 1e3
    gaps = gaps[gaps < 1.5 * PERIOD_MS]  # a gap that spans a fault or the change of path is not the period
    duty = w.sum() * 1e-6 / (len(s) * PERIOD_MS * 1e-3) * 100
    print(f"\n{name}: {len(s)} iterations")
    print(f"  one iteration, us: min {w.min():.1f} mean {w.mean():.1f} max {w.max():.1f}  ({duty:.3f}% of the CPU at 10 Hz)")
    if len(gaps):
        print(f"  period between iterations, ms: min {gaps.min():.3f} mean {gaps.mean():.3f} max {gaps.max():.3f}  (peak to peak {np.ptp(gaps) * 1e3:.1f} us)")

print("\nCut-offs:")
if len(mark_r) == 0:
    print("  none in the capture")
for k, m in enumerate(mark_r):
    off = heat_f[heat_f >= m]
    cleared = mark_f[mark_f > m]
    if (int(a[m]) & 1) == 0:
        print(f"  fault {k + 1} at {m / rate:.3f} s: the heater was already off (a low phase of the PWM), nothing to time")
        continue
    if len(off) == 0 or (len(cleared) and off[0] > cleared[0]):
        print(f"  fault {k + 1} at {m / rate:.3f} s: the heater output did not go off while the marker was up")
        continue
    lat = (off[0] - m) / rate * 1e6
    held = (cleared[0] - m) / rate if len(cleared) else float("nan")
    print(f"  fault {k + 1} at {m / rate:.3f} s: heater off {lat:.2f} us after the marker; the marker stayed up {held:.2f} s")

longest = max(w.max() for w in [(it[:, 1] - it[:, 0]) / rate * 1e6])
bound_ms = SAMPLE_PERIOD_MS + longest * 1e-3
print(f"\nWorst case, over-temperature to heater off: a sample every {SAMPLE_PERIOD_MS:.0f} ms plus the longest iteration "
      f"({longest:.1f} us) is {bound_ms:.2f} ms, to which the ADC conversion (not on any pin) and the marker-to-heater time above add; "
      f"the criterion proposes 20 ms.")
