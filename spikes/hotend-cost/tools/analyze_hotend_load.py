"""The hotend loop beside the extruder's step stream (issue #21, step 3), from an analyser capture of
toolhead_l3a_hotend, with the main board running main_l3a_pull (or a longer image).

Channels (one byte per sample, bit n = channel Dn, as capture.py of spikes/can-link writes them):
  D0  PB3  mirror of the heater output PB13 (the PWM is fixed at 50% in this image, so it has edges)
  D1  PD3  high from the count being read to the duty being computed: one control iteration
  D2  PB4  the STEP mirror of the toolhead
  D3  PB8  high while the step interrupt runs
  D4  PB9  the fault marker: rises where the safety compare finds a fault        ground to ground

It reports the width of an iteration (float and integer told apart by width: the float one is over 50 us),
the jitter of the 100 ms period of the loop, the high time of the 50% PWM, the share of the core taken by
the step interrupt, whether steps were being made, and the time from a fault marker to the heater off.
The file is read in blocks, so a capture of ten minutes does not have to fit in memory.

Usage: python analyze_hotend_load.py capture.bin [rate_hz]
"""
import sys

import numpy as np

path = sys.argv[1]
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
PERIOD_MS = 100.0
FLOAT_MIN_US = 50.0

a = np.memmap(path, dtype=np.uint8, mode="r")
n = len(a)
limit = n - int(0.0001 * rate)  # sigrok leaves spurious transitions in the last samples
BLOCK = 1 << 26


def edges(bit):
    rises, falls = [], []
    prev = int((a[0] >> bit) & 1)
    for start in range(0, n, BLOCK):
        x = ((np.asarray(a[start:start + BLOCK]) >> bit) & 1).astype(np.int8)
        d = np.diff(np.concatenate(([prev], x)))
        rises.append(start + np.nonzero(d > 0)[0])
        falls.append(start + np.nonzero(d < 0)[0])
        prev = int(x[-1])
    r, f = np.concatenate(rises), np.concatenate(falls)
    return r[r < limit], f[f < limit]


def pulses(rise, fall):
    out = []
    j = 0
    for r in rise:
        while j < len(fall) and fall[j] <= r:
            j += 1
        if j < len(fall):
            out.append((r, fall[j]))
    return np.array(out, dtype=np.int64).reshape(-1, 2)


heat_r, heat_f = edges(0)
busy_r, busy_f = edges(1)
step_r, _ = edges(2)
isr_r, isr_f = edges(3)
mark_r, mark_f = edges(4)
it = pulses(busy_r, busy_f)
isr = pulses(isr_r, isr_f)
dur = n / rate
print(f"{path}: {dur:.1f} s at {rate / 1e6:.0f} MHz; iterations {len(it)}, STEP edges {len(step_r)}, step interrupt entries {len(isr)}, "
      f"heater edges {len(heat_r)} up {len(heat_f)} down, fault markers {len(mark_r)}")
if len(it) < 5:
    print("no control iterations seen: check D1 on PD3 and that the toolhead_l3a_hotend image runs")
    sys.exit(1)

w = (it[:, 1] - it[:, 0]) / rate * 1e6
is_float = w > FLOAT_MIN_US
print(f"\nSteps were being made: {len(step_r)} rising edges of STEP ({len(step_r) / dur:.0f} a second on average)")
if len(isr):
    isr_w = (isr[:, 1] - isr[:, 0]) / rate * 1e6
    print(f"Step interrupt: {len(isr) / dur:.0f} entries a second, {isr_w.sum() * 1e-6 / dur * 100:.2f}% of the core over the whole capture, "
          f"longest {isr_w.max():.1f} us")

for name, sel in (("float", is_float), ("integer", ~is_float)):
    if sel.sum() < 2:
        print(f"\n{name}: fewer than two iterations")
        continue
    print(f"\n{name} iterations: {int(sel.sum())}, width us min {w[sel].min():.1f} mean {w[sel].mean():.1f} max {w[sel].max():.1f}")

gaps = np.diff(it[:, 0]) / rate * 1e3
gaps = gaps[gaps < 1.5 * PERIOD_MS]  # a gap that spans a fault is not the period
if len(gaps):
    print(f"\nPeriod between iterations (all {len(gaps) + 1}), ms: min {gaps.min():.3f} mean {gaps.mean():.3f} max {gaps.max():.3f}")
    print(f"  jitter peak to peak {np.ptp(gaps) * 1e3:.1f} us = {np.ptp(gaps) / PERIOD_MS * 100:.4f}% of the period (the criterion proposes at most 10%)")

# the PWM: a fixed 50% duty, so the high time is 50 ms by construction and any spread is the loop's latency
hp = pulses(heat_r, heat_f)
if len(hp):
    high = (hp[:, 1] - hp[:, 0]) / rate * 1e3
    high = high[(high > 20.0) & (high < 80.0)]
    if len(high):
        print(f"\nPWM high time, ms (50 expected): {len(high)} periods, min {high.min():.3f} mean {high.mean():.3f} max {high.max():.3f} "
              f"(peak to peak {np.ptp(high) * 1e3:.1f} us)")

print("\nCut-offs:")
if len(mark_r) == 0:
    print("  none in the capture")
for k, m in enumerate(mark_r):
    end = mark_f[mark_f > m]
    until = end[0] if len(end) else n
    came_back = int(((heat_r > m) & (heat_r < until)).sum())  # a rise while the marker is up would be a heater that came back
    if (int(a[m]) & 1) == 0:
        print(f"  fault {k + 1} at {m / rate:.3f} s: the heater was already off (a low phase of the PWM), nothing to time; "
              f"{came_back} rises while the marker was up")
        continue
    off = heat_f[heat_f >= m]
    if len(off) == 0 or off[0] > until:
        print(f"  fault {k + 1} at {m / rate:.3f} s: the heater output did not go off while the marker was up")
        continue
    print(f"  fault {k + 1} at {m / rate:.3f} s: heater off {(off[0] - m) / rate * 1e6:.2f} us after the marker; "
          f"{came_back} rises while the marker was up")
longest = w.max()
print(f"\nWorst case, over-temperature to heater off: a sample every 10 ms plus the longest iteration ({longest:.1f} us) is "
      f"{10.0 + longest * 1e-3:.2f} ms, to which the ADC conversion (on no pin) and the marker-to-heater time add; the criterion proposes 20 ms.")
