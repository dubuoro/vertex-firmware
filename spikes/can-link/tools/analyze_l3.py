"""L3 step 2: CPU load and timing of the toolhead's step interrupt, from an analyser capture.

Channels of a capture made by capture.py (one byte per sample, bit n = channel Dn):
  D0  PB4  the STEP mirror      D1  PB3  high while the step interrupt runs      ground to ground

The toolhead (toolhead_l3) plays three tables forever: constant rate, pressure advance, ripple.
For each run found in the capture this reports the steps against the table's count, the interval
and pulse width of STEP, the duty of the interrupt (its CPU load), the width of the interrupt that
makes a rise and of the one that makes a fall, and how far each step is from the time the table
gives, after removing the linear drift between the toolhead's crystal and the analyser's.

Usage: python analyze_l3.py capture.bin [rate_hz] [tables.hpp]
"""
import pathlib
import re
import sys

import numpy as np

path = sys.argv[1]
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
tables = pathlib.Path(sys.argv[3]) if len(sys.argv) > 3 else pathlib.Path(__file__).resolve().parent.parent / "targets" / "stm32g0" / "l3_tables.hpp"
NAMES = ["CONSTANT", "PRESSURE_ADVANCE", "RIPPLE"]
TICK_US = 0.5  # 2 MHz, as in the firmware

a = np.fromfile(path, dtype=np.uint8)
n_samples = len(a)


def edges(bit):
    x = ((a >> bit) & 1).astype(np.int8)
    d = np.diff(x)
    rise = np.nonzero(d > 0)[0] + 1
    fall = np.nonzero(d < 0)[0] + 1
    # sigrok leaves a burst of spurious transitions in the last samples of a capture
    limit = n_samples - int(0.0001 * rate)
    return rise[rise < limit], fall[fall < limit]


def pulses(rise, fall):
    """Pairs (start, end) of the highs, in samples."""
    out = []
    j = 0
    for r in rise:
        while j < len(fall) and fall[j] <= r:
            j += 1
        if j < len(fall):
            out.append((r, fall[j]))
    return np.array(out, dtype=np.int64).reshape(-1, 2)


def expected_ticks(name):
    """Replay a table of the header in the firmware's arithmetic: the tick of every step."""
    text = tables.read_text(encoding="utf-8")
    block = re.search(r"inline constexpr Seg " + name + r"\[\] = \{(.*?)\n\};", text, re.S).group(1)
    ticks = []
    phase = 0
    for m in re.finditer(r"\{(-?\d+)LL, (\d+)u, (-?\d+), (\d+)u\}", block):
        p, interval, add, count = int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))
        if count == 0:
            phase = p
            continue
        acc = interval << 4
        for _ in range(count):
            phase += acc
            acc += add
            ticks.append((phase + 32768) >> 16)
    return np.array(ticks, dtype=np.int64)


s_rise, s_fall = edges(0)
b_rise, b_fall = edges(1)
print(f"{path}: {n_samples / rate:.1f} s at {rate / 1e6:.0f} MHz; STEP rising edges {len(s_rise)}, interrupt highs {len(b_rise)}")
if len(s_rise) < 100:
    print("no step train seen: check D0 on PB4 and that the EBB42 was reset after the flash")
    sys.exit(1)

# Runs: a gap of more than 0.2 s between steps starts a new one.
gaps = np.diff(s_rise)
cuts = np.nonzero(gaps > 0.2 * rate)[0] + 1
runs = np.split(np.arange(len(s_rise)), cuts)
busy = pulses(b_rise, b_fall)
stepp = pulses(s_rise, s_fall)
ok = True
# A few edges of channel noise before or after the trains are not a run.
stray = [idx for idx in runs if len(idx) < 100]
if stray:
    print(f"ignored {len(stray)} stray groups of {sum(len(i) for i in stray)} edges")
runs = [idx for idx in runs if len(idx) >= 100]
for k, idx in enumerate(runs):
    name = NAMES[k % 3]
    r = s_rise[idx]
    t0, t1 = r[0], r[-1]
    exp = expected_ticks(name)
    dur_s = (t1 - t0) / rate
    iv_us = np.diff(r) / rate * 1e6
    print(f"\nrun {k + 1}: {name}, {len(r)} steps (table {len(exp)}), {dur_s:.3f} s, mean {len(r) / dur_s:.0f} steps/s")
    print(f"  step interval us: min {iv_us.min():.2f} mean {iv_us.mean():.2f} max {iv_us.max():.2f}")
    w = stepp[(stepp[:, 0] >= t0) & (stepp[:, 0] <= t1)]
    wu = (w[:, 1] - w[:, 0]) / rate * 1e6
    print(f"  STEP pulse width us: min {wu.min():.2f} mean {wu.mean():.2f} max {wu.max():.2f} (2.00 by design)")

    sel = busy[(busy[:, 0] >= t0 - int(1e-3 * rate)) & (busy[:, 0] <= t1 + int(1e-3 * rate))]
    width_us = (sel[:, 1] - sel[:, 0]) / rate * 1e6
    duty = (sel[:, 1] - sel[:, 0]).sum() / ((t1 - t0) + 2e-3 * rate)
    print(f"  interrupt: {len(sel)} entries ({len(sel) / dur_s:.0f}/s), duty {duty * 100:.1f}% of the CPU, width us min {width_us.min():.2f} mean {width_us.mean():.2f} max {width_us.max():.2f}")
    # the interrupt that makes a rise holds the rising edge of STEP, the one that makes a fall holds its falling edge
    starts = sel[:, 0]
    ends = sel[:, 1]

    def inside(edge_samples):
        i = np.searchsorted(starts, edge_samples, side="right") - 1
        good = (i >= 0)
        i = np.where(good, i, 0)
        good &= ends[i] >= edge_samples
        return np.unique(i[good])

    rise_isr = inside(r)
    fall_isr = inside(s_fall[(s_fall >= t0) & (s_fall <= t1 + int(1e-3 * rate))])
    if len(rise_isr) and len(fall_isr):
        wr = width_us[rise_isr]
        wf = width_us[fall_isr]
        print(f"  rise interrupt us: mean {wr.mean():.2f} max {wr.max():.2f}; fall interrupt us: mean {wf.mean():.2f} max {wf.max():.2f}")

    if len(r) == len(exp):
        got = (r - r[0]) / rate * 1e6
        want = (exp - exp[0]) * TICK_US
        slope, offset = np.polyfit(want, got, 1)
        res = got - (slope * want + offset)
        print(f"  against the table: drift {1e6 * (slope - 1):+.1f} ppm (toolhead crystal against the analyser's), residual us: max {np.abs(res).max():.2f} std {res.std():.2f}")
    else:
        print("  steps differ from the table: no comparison (a missed or an extra step, or the capture began or ended inside the run)")
        ok = False

print("\nA duty over 100% or a residual that grows along the run would mean the interrupt does not keep up; the figures are read, not judged: no limit is fixed for them.")
sys.exit(0 if ok else 1)
