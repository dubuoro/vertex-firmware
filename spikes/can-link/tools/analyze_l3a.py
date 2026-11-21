"""L3a: skew of the toolhead's extruder steps against the main board's reference marker, from a capture.

Channels of a capture made by capture.py (one byte per sample, bit n = channel Dn):
  D0  GPIO 2  main board marker, at the planned time of every 100th step of the table
  D1  PB4     STEP mirror of the toolhead
  D2  PB3     high while the toolhead's step interrupt runs
  D3  PB9     high while the toolhead's FDCAN interrupt runs (optional)            ground to ground

The main board plays five runs: constant, pressure advance, ripple, pressure advance with a loss
(GPIO 2 held high for 1 s from the transmit-done of the last frame of the stream, the toolhead must
stop by itself) and pressure advance again after a RESUME. For each normal run this pairs
marker k with step 100 k of the same run and reports the offset STEP minus marker, which is the
skew of the criterion plus the fixed latency of the two edges (the interrupt entry of the toolhead,
the spin of the main board's timer). The steps of the run must equal the table's count, or the
pairing by index is not trusted and the run is reported as such.

A run of steps cut short with no stop marker is an outage of the link (a cable pulled): the time from
the last frame the toolhead received (the last FDCAN interrupt before the silence, D3) to the last
step is the stop latency of criterion 4. With --pull every run is a pressure advance (main_l3a_pull).

Usage: python analyze_l3a.py capture.bin [rate_hz] [tables.hpp] [--pull]
"""
import pathlib
import re
import sys

import numpy as np

args = [a for a in sys.argv[1:] if not a.startswith("--")]
PULL = "--pull" in sys.argv
path = args[0]
rate = int(float(args[1])) if len(args) > 1 else 8_000_000
tables = pathlib.Path(args[2]) if len(args) > 2 else pathlib.Path(__file__).resolve().parent.parent / "shared" / "l3_tables_us.hpp"
NAMES = ["CONSTANT", "PRESSURE_ADVANCE", "RIPPLE", "PRESSURE_ADVANCE", "PRESSURE_ADVANCE"]
LOSS_HOLD_S = 0.1  # a marker held high at least this long is the stop of the loss run
OUTAGE_GAP_S = 0.05  # during a run a frame comes every 5 ms or less; a longer silence is an outage
if PULL:
    NAMES = ["PRESSURE_ADVANCE"] * 64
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
# The shortest step interval of any table is 76 us. Edges closer than 20 us to the one before are
# not steps but noise on D1 (seen while a cable was reseated); the toolhead's own step count shows
# that it played none of them.
MIN_STEP_INTERVAL_US = 20.0
noise = np.concatenate(([False], np.diff(s_rise) < MIN_STEP_INTERVAL_US * 1e-6 * rate))
if noise.any():
    print(f"ignored {int(noise.sum())} edges on D1 closer than {MIN_STEP_INTERVAL_US:.0f} us to the one before (noise)")
s_rise = s_rise[~noise]
b_rise, b_fall = edges(2)
mk_all = pulses(m_rise, m_fall)
width_us = (mk_all[:, 1] - mk_all[:, 0]) / rate * 1e6
stops = mk_all[width_us >= LOSS_HOLD_S * 1e6][:, 0]  # the loss run's stop marker
mk = mk_all[(width_us >= MARKER_MIN_US) & (width_us < LOSS_HOLD_S * 1e6)][:, 0]  # step markers only
d_rise, d_fall = edges(3)
fdcan = pulses(d_rise, d_fall)
busy = pulses(b_rise, b_fall)
print(f"{path}: {n_samples / rate:.1f} s at {rate / 1e6:.0f} MHz; STEP edges {len(s_rise)}, markers {len(mk)}, interrupt highs {len(busy)}")
if len(s_rise) < 100 or len(mk) < 2:
    print("no step train or no markers seen: check D0 on GPIO 2, D1 on PB4 and that both boards were reset")
    sys.exit(1)

cuts = np.nonzero(np.diff(s_rise) > 0.2 * rate)[0] + 1
runs = [idx for idx in np.split(np.arange(len(s_rise)), cuts) if len(idx) >= 100]
print(f"runs of steps: {len(runs)}; stop markers: {len(stops)}; FDCAN interrupt highs: {len(fdcan)}")
ok = True
all_dev = []
for k, idx in enumerate(runs):
    name = NAMES[k] if k < len(NAMES) else NAMES[k % 3]
    steps = s_rise[idx]
    t0, t1 = steps[0], steps[-1]
    expected = steps_of(name)
    stop = stops[(stops >= t0 - int(0.01 * rate)) & (stops <= t1 + int(0.2 * rate))]
    if len(stop):
        # the loss run: the stream stopped at the marker, the toolhead had to stop by itself
        tm = stop[0]
        after = steps[steps > tm]
        last = steps[-1]
        print(f"\nrun {k + 1}: {name} with a loss: {len(steps)} steps of {expected}, stop marker at {(tm - t0) / rate:.3f} s into the run")
        print(f"  steps after the marker: {len(after)}; the last step is {(last - tm) / rate * 1e3:.3f} ms after it (deadline 20 ms)")
        if len(after):
            iv = np.diff(np.concatenate(([tm], after))) / rate * 1e3
            print(f"  gaps from the marker through the last steps: first {iv[0]:.3f} ms, longest {iv.max():.3f} ms")
        continue
    mrun = mk[(mk >= t0 - int(0.01 * rate)) & (mk <= t1 + int(0.01 * rate))]
    print(f"\nrun {k + 1}: {name}, {len(steps)} steps (table {expected}), {len(mrun)} markers (expected {expected // EVERY})")
    if len(steps) != expected or len(mrun) != expected // EVERY:
        if len(steps) < expected and len(d_rise):
            # cut short: find the outage by the last frame the toolhead received before the silence
            gaps = np.diff(d_rise)
            cand = np.nonzero((gaps >= OUTAGE_GAP_S * rate) & (d_rise[:-1] <= t1) & (d_rise[:-1] >= t0 - int(0.1 * rate)))[0]
            if len(cand):
                i = cand[-1]
                last_rx, back = d_rise[i], d_rise[i + 1]
                after = steps[steps > last_rx]
                print(f"  cut by an outage: {len(steps)} steps of {expected}; last frame received {(last_rx - t0) / rate:.3f} s into the run, frames back {(back - last_rx) / rate:.3f} s later")
                print(f"  the last step is {(t1 - last_rx) / rate * 1e3:.3f} ms after the last frame received (deadline 20 ms); {len(after)} steps after it")
                print(f"  steps between the last one and the next run: none (a run is separated from the next by a gap of more than 0.2 s)")
                continue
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
    if len(fdcan):
        fsel = fdcan[(fdcan[:, 0] >= t0) & (fdcan[:, 0] <= t1)]
        if len(fsel):
            fw = (fsel[:, 1] - fsel[:, 0]) / rate * 1e6
            print(f"  FDCAN interrupt: {len(fsel) / ((t1 - t0) / rate):.0f} entries/s, duty {fw.sum() * 1e-6 / ((t1 - t0) / rate) * 100:.2f}% of the CPU, width us mean {fw.mean():.2f} max {fw.max():.2f}")

if all_dev:
    d = np.concatenate(all_dev)
    print(f"\nall runs: largest distance from each run's mean {np.abs(d).max():.2f} us, sigma {d.std():.2f} us over {len(d)} markers")
    print("criterion 3 as proposed: skew at most 100 us; the figures include the capture's resolution (0.125 us) and the two fixed latencies,")
    print("so the mean of each run is the fixed part and the distance from it is the variable one")
sys.exit(0 if ok else 1)
