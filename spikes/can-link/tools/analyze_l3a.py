"""L3a: skew of the toolhead's extruder steps against the main board's reference marker, from a capture.

Channels of a capture made by capture.py (one byte per sample, bit n = channel Dn):
  D0  GPIO 2  main board marker, at the planned time of every 100th step of the table
  D1  PB4     STEP mirror of the toolhead
  D2  PB3     high while the toolhead's step interrupt runs                       ground to ground

The main board plays three tables (constant, pressure advance, ripple); for each run this pairs
marker k with step 100 k of the same run and reports the offset STEP minus marker, which is the
skew of the criterion plus the fixed latency of the two edges (the interrupt entry of the toolhead,
the spin of the main board's timer). The steps of the run must equal the table's count, or the
pairing by index is not trusted and the run is reported as such.

Usage: python analyze_l3a.py capture.bin [rate_hz] [tables.hpp]
"""
import pathlib
import re
import sys

import numpy as np

path = sys.argv[1]
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
tables = pathlib.Path(sys.argv[3]) if len(sys.argv) > 3 else pathlib.Path(__file__).resolve().parent.parent / "shared" / "l3_tables_us.hpp"
NAMES = ["CONSTANT", "PRESSURE_ADVANCE", "RIPPLE"]
EVERY = 100
MARKER_MIN_US = 20.0  # the marker is 100 us wide; channel noise is under 1 us

a = np.fromfile(path, dtype=np.uint8)
n_samples = len(a)
header = tables.read_text(encoding="utf-8")


def steps_of(name):
    return int(re.search(name + r"_STEPS = (\d+)u", header).group(1))


def edges(bit):
    x = ((a >> bit) & 1).astype(np.int8)
    d = np.diff(x)
    rise = np.nonzero(d > 0)[0] + 1
    fall = np.nonzero(d < 0)[0] + 1
    limit = n_samples - int(0.0001 * rate)  # sigrok leaves spurious transitions in the last samples
    return rise[rise < limit], fall[fall < limit]


def pulses(rise, fall):
    out = []
    j = 0
    for r in rise:
        while j < len(fall) and fall[j] <= r:
            j += 1
        if j < len(fall):
            out.append((r, fall[j]))
    return np.array(out, dtype=np.int64).reshape(-1, 2)


m_rise, m_fall = edges(0)
s_rise, _ = edges(1)
b_rise, b_fall = edges(2)
mk = pulses(m_rise, m_fall)
mk = mk[(mk[:, 1] - mk[:, 0]) / rate * 1e6 >= MARKER_MIN_US][:, 0]  # real markers only
busy = pulses(b_rise, b_fall)
print(f"{path}: {n_samples / rate:.1f} s at {rate / 1e6:.0f} MHz; STEP edges {len(s_rise)}, markers {len(mk)}, interrupt highs {len(busy)}")
if len(s_rise) < 100 or len(mk) < 2:
    print("no step train or no markers seen: check D0 on GPIO 2, D1 on PB4 and that both boards were reset")
    sys.exit(1)

cuts = np.nonzero(np.diff(s_rise) > 0.2 * rate)[0] + 1
runs = [idx for idx in np.split(np.arange(len(s_rise)), cuts) if len(idx) >= 100]
ok = True
all_dev = []
for k, idx in enumerate(runs):
    name = NAMES[k % 3]
    steps = s_rise[idx]
    t0, t1 = steps[0], steps[-1]
    expected = steps_of(name)
    mrun = mk[(mk >= t0 - int(0.01 * rate)) & (mk <= t1 + int(0.01 * rate))]
    print(f"\nrun {k + 1}: {name}, {len(steps)} steps (table {expected}), {len(mrun)} markers (expected {expected // EVERY})")
    if len(steps) != expected or len(mrun) != expected // EVERY:
        print("  steps or markers differ from the table: no pairing by index")
        ok = False
        continue
    stp = steps[EVERY - 1 :: EVERY][: len(mrun)]
    off = (stp - mrun) / rate * 1e6
    dev = off - off.mean()
    all_dev.append(dev)
    when = (mrun - mrun[0]) / rate
    slope = np.polyfit(when, off, 1)[0] if len(mrun) > 2 else 0.0
    print(f"  offset STEP - marker us: mean {off.mean():.2f} min {off.min():.2f} max {off.max():.2f} peak to peak {np.ptp(off):.2f} sigma {off.std():.2f}")
    print(f"  largest distance from the mean {np.abs(dev).max():.2f} us; trend {slope:+.3f} us/s")
    sel = busy[(busy[:, 0] >= t0 - int(1e-3 * rate)) & (busy[:, 0] <= t1 + int(1e-3 * rate))]
    duty = (sel[:, 1] - sel[:, 0]).sum() / ((t1 - t0) + 2e-3 * rate)
    print(f"  interrupt duty {duty * 100:.1f}% of the CPU")

if all_dev:
    d = np.concatenate(all_dev)
    print(f"\nall runs: largest distance from each run's mean {np.abs(d).max():.2f} us, sigma {d.std():.2f} us over {len(d)} markers")
    print("criterion 3 as proposed: skew at most 100 us; the figures include the capture's resolution (0.125 us) and the two fixed latencies,")
    print("so the mean of each run is the fixed part and the distance from it is the variable one")
sys.exit(0 if ok else 1)
