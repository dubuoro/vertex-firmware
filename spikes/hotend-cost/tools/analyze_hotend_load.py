"""The hotend loop beside the extruder's step stream (issue #21, step 3), from an analyser capture of
toolhead_l3a_hotend, with the main board running main_l3a_pull (about 90 s) or main_l3a_long (about ten minutes).

Channels (one byte per sample, bit n = channel Dn, as capture.py of spikes/can-link writes them):
  D0  PB3  mirror of the heater output PB13 (the PWM is fixed at 50% in this image, so it has edges)
  D1  PD3  high from the count being read to the duty being computed: one control iteration
  D2  PB4  the STEP mirror of the toolhead
  D3  PB8  high while the step interrupt runs
  D4  PB9  the fault marker: rises where the safety compare finds a fault        ground to ground

It reports the width of an iteration (float and integer told apart by width: the float one is over 50 us),
with the stream of steps on (a step in the 20 ms before the iteration) and off, the jitter of the 100 ms
period of the loop in each case, the high time of the 50% PWM, the share of the core taken by the step
interrupt, and the time from a fault marker to the heater off. A reset of the EBB42 holds the pins high for
a while (PB8 for 100 ms or more): that window and 0.5 s after it are left out of every figure, and said so.
The file is read in blocks, so a capture of ten minutes does not have to fit in memory.

Usage: python analyze_hotend_load.py capture.bin [rate_hz]
"""
import sys

import numpy as np

path = sys.argv[1]
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
PERIOD_MS = 100.0
FLOAT_MIN_US = 50.0
STREAM_WINDOW_S = 0.02
RESET_MIN_S = 0.1
RESET_AFTER_S = 0.5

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
    """(start, end) of every high that has both edges, in samples."""
    f = fall[np.searchsorted(fall, rise[0], side="right"):] if len(rise) and len(fall) else fall[:0]
    m = min(len(rise), len(f))
    r, f = rise[:m], f[:m]
    if m and not np.all(f > r):  # not a clean alternation: pair one by one
        out, j = [], 0
        for x in rise:
            while j < len(fall) and fall[j] <= x:
                j += 1
            if j < len(fall):
                out.append((x, fall[j]))
        return np.array(out, dtype=np.int64).reshape(-1, 2)
    return np.stack([r, f], axis=1).astype(np.int64) if m else np.zeros((0, 2), dtype=np.int64)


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

# resets of the EBB42: PB8 held high for a long time
isr_w = (isr[:, 1] - isr[:, 0]) / rate
resets = isr[isr_w >= RESET_MIN_S] if len(isr) else isr
reset_windows = [(s / rate - 0.1, e / rate + RESET_AFTER_S) for s, e in resets]
for s, e in resets:
    print(f"\nreset of the toolhead at {s / rate:.3f} s ({(e - s) / rate * 1e3:.0f} ms with PB8 held high): left out of every figure")


def in_reset(t):
    t = np.atleast_1d(t)
    out = np.zeros(len(t), dtype=bool)
    for lo, hi in reset_windows:
        out |= (t >= lo) & (t <= hi)
    return out


isr = isr[isr_w < RESET_MIN_S]
isr_w = (isr[:, 1] - isr[:, 0]) / rate * 1e6

start = it[:, 0] / rate
w = (it[:, 1] - it[:, 0]) / rate * 1e6
ok = ~in_reset(start)
st = step_r / rate
idx = np.searchsorted(st, start)
prev_step = np.where(idx > 0, st[np.maximum(idx - 1, 0)], -1e9)
active = (start - prev_step) < STREAM_WINDOW_S

good_it = it[ok]
print(f"\nIterations used: {int(ok.sum())} of {len(it)}, from {start[ok][0]:.1f} s to {start[ok][-1]:.1f} s: {start[ok][-1] - start[ok][0]:.0f} s of the loop")
span = st[-1] - st[0] if len(st) else 0.0
print(f"Steps were being made: {len(step_r)} rising edges of STEP ({len(step_r) / dur:.0f} a second on average, {span:.0f} s from the first to the last)")
if len(isr):
    print(f"Step interrupt: {len(isr)} entries, width us mean {isr_w.mean():.2f} longest {isr_w.max():.1f}; "
          f"{isr_w.sum() * 1e-6 / max(span, 1e-9) * 100:.2f}% of the core over the {span:.0f} s in which steps were made")

print("\nOne iteration, width us:")
for name, sel in (("stream on ", ok & active), ("stream off", ok & ~active)):
    for path_name, ps in (("float  ", w > FLOAT_MIN_US), ("integer", w <= FLOAT_MIN_US)):
        s = sel & ps
        if s.sum() > 1:
            print(f"  {name} {path_name}: {int(s.sum()):5d} iterations, min {w[s].min():6.1f} mean {w[s].mean():6.1f} max {w[s].max():6.1f}")

gaps = np.diff(start) * 1e3
usable = (gaps > 0.9 * PERIOD_MS) & (gaps < 1.1 * PERIOD_MS) & ok[1:] & ok[:-1]  # a gap that spans a fault or a reset is not the period
print("\nPeriod between iterations, ms (the criterion proposes a jitter of at most 10% of the period):")
for name, sel in (("all           ", usable), ("stream on      ", usable & active[1:] & active[:-1]), ("stream off     ", usable & ~active[1:] & ~active[:-1])):
    g = gaps[sel]
    if len(g) > 1:
        print(f"  {name}: {len(g):5d} gaps, min {g.min():.4f} mean {g.mean():.4f} max {g.max():.4f}, "
              f"jitter peak to peak {np.ptp(g) * 1e3:.1f} us = {np.ptp(g) / PERIOD_MS * 100:.4f}% of the period")

hp = pulses(heat_r, heat_f)
if len(hp):
    keep = ~in_reset(hp[:, 0] / rate)
    high = (hp[keep, 1] - hp[keep, 0]) / rate * 1e3
    high = high[(high > 20.0) & (high < 80.0)]
    if len(high):
        print(f"\nPWM high time, ms (50 expected): {len(high)} periods, min {high.min():.3f} mean {high.mean():.3f} max {high.max():.3f} "
              f"(peak to peak {np.ptp(high) * 1e3:.1f} us)")

print("\nCut-offs:")
real = [m for m in mark_r if not in_reset(m / rate)[0]]
if len(real) == 0:
    print("  none in the capture")
for k, m in enumerate(real):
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
longest = w[ok].max()
print(f"\nWorst case, over-temperature to heater off: a sample every 10 ms plus the longest iteration ({longest:.1f} us) is "
      f"{10.0 + longest * 1e-3:.2f} ms, to which the ADC conversion (on no pin) and the marker-to-heater time add; the criterion proposes 20 ms.")
