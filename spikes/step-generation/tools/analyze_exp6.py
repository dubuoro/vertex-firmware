"""Flash-write analysis of an experiment 6 capture (see capture.py for the channel map).

Usage: python analyze_exp6.py <capture.bin> <rate_hz> [--phase-seconds 20] [--rates 40000,...]

Marker conventions of src/exp6/main.cpp: a phase starts with a burst of N short pulses (N = phase
number + 1, about 20 us each); during a phase the marker is high for the whole duration of each
flash operation (NVS set and commit, sector or block erase, write). The script finds the phases
as the runs of STEP activity separated by more than 0.5 s, cross-checks the phase number with the
burst before it, and for each phase prints per axis: the number of STEP rising edges against the
commanded count, and the gaps between consecutive rising edges, separately for gaps that overlap
a marker-high window (a flash operation was running) and for the others. A gap over 1.5 times the
nominal period inside a window is a step delayed by the operation; outside a window it is some
other fault. Prints text only; it judges nothing about what the firmware printed.

Default phases (PHASES in src/exp6/main.cpp): baseline, NVS, raw sector, raw 64 KB block at R =
40,000 steps/s, then raw sector at 80,000. Streams the file in chunks.
"""
import argparse
import sys

AXES = "XYZ"
STEP_CH, EN_CH, MARKER_CH = [0, 2, 4], 6, 7
NAMES = ["baseline", "NVS commits", "raw sector erase + writes", "raw 64 KB block erase + writes",
         "raw sector erase + writes at 2R"]
PHASE_GAP_S = 0.5          # no STEP edge for this long separates two phases
# The firmware makes a phase-id pulse with esp_rom_delay_us(20), so a burst pulse is about 20 us
# high. Only pulses in this band are bursts; anything else is a flash operation, including one
# shorter than 10 us or between 35 and 60 us, which a plain "shorter than 60 us" rule counted
# into the next burst (#62).
BURST_MIN_US, BURST_MAX_US = 10.0, 35.0
CHUNK = 1 << 24


def splitMarker(pulses, us):
    """Splits marker pulses (rise, fall in samples) into phase-id bursts and flash operations."""
    bursts = [(r, f) for r, f in pulses if BURST_MIN_US <= (f - r) / us <= BURST_MAX_US]
    ops = [(r, f) for r, f in pulses if not BURST_MIN_US <= (f - r) / us <= BURST_MAX_US]
    return bursts, ops


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("capture", help="raw capture, one byte per sample, bit n = channel Dn")
    ap.add_argument("rate_hz", type=float, help="sample rate of the capture")
    ap.add_argument("--phase-seconds", type=float, default=20.0, help="EXP6_PHASE_S of the build")
    ap.add_argument("--rates", default="40000,40000,40000,40000,80000",
                    help="steps/s per axis of each phase, comma separated")
    args = ap.parse_args()
    global np
    try:
        import numpy as np
    except ImportError:
        sys.exit("numpy is required: pip install -r requirements-dev.txt, or pip install numpy")
    fs, path = args.rate_hz, args.capture
    us = fs / 1e6
    rates = [int(x) for x in args.rates.split(",")]
    n = len(np.memmap(path, dtype=np.uint8, mode="r"))
    print(f"{path}: {n} samples, {n / fs:.1f} s at {fs / 1e6:g} MHz")

    rises = [[], [], []]
    prev = {ch: 0 for ch in STEP_CH + [MARKER_CH]}
    m_rise, m_fall = [], []
    en_tr, en_prev, en_low = 0, None, 0
    with open(path, "rb") as f:
        pos = 0
        while pos < n:
            c = np.frombuffer(f.read(min(CHUNK, n - pos)), dtype=np.uint8)
            if len(c) == 0:
                break
            for ch in STEP_CH + [MARKER_CH]:
                b = ((c >> ch) & 1).astype(np.int8)
                d = np.diff(np.concatenate(([prev[ch]], b)))
                prev[ch] = int(b[-1])
                if ch == MARKER_CH:
                    m_rise += list(np.nonzero(d == 1)[0] + pos)
                    m_fall += list(np.nonzero(d == -1)[0] + pos)
                else:
                    rises[STEP_CH.index(ch)].append(np.nonzero(d == 1)[0] + pos)
            en = ((c >> EN_CH) & 1).astype(np.int8)
            en_low += int(np.count_nonzero(en == 0))
            en_tr += int(np.count_nonzero(np.diff(en))) + (0 if en_prev is None else int(en[0] != en_prev))
            en_prev = int(en[-1])
            pos += len(c)
    if m_fall and m_rise and m_fall[0] < m_rise[0]:
        m_fall = m_fall[1:]
    rises = [np.concatenate(x) if x else np.array([], dtype=np.int64) for x in rises]
    print(f"DRIVER_ENABLE (D6): {en_tr} transitions, {en_low} samples low "
          f"{'(held high, as required)' if en_tr == 0 and en_low == 0 else '  <-- NOT held high'}")
    if len(rises[0]) == 0:
        print("no STEP X edges found: wrong capture, or the board did not run")
        return

    pulses = list(zip(m_rise, m_fall))
    bursts, ops = splitMarker(pulses, us)
    short = np.array([r for r, _ in bursts], dtype=np.int64)

    # Phases: runs of STEP X activity.
    x = rises[0]
    cuts = np.nonzero(np.diff(x) > PHASE_GAP_S * fs)[0]
    starts = np.concatenate(([0], cuts + 1))
    ends = np.concatenate((cuts, [len(x) - 1]))
    print(f"{len(starts)} phases found (separated by more than {PHASE_GAP_S} s without STEP X edges), "
          f"{len(ops)} marker-high windows outside the {BURST_MIN_US:g} to {BURST_MAX_US:g} us burst band")
    ops_r = np.array([r for r, _ in ops], dtype=np.int64)
    ops_f = np.array([f for _, f in ops], dtype=np.int64)

    for i, (s, e) in enumerate(zip(starts, ends)):
        t0, t1 = int(x[s]), int(x[e])
        burst = int(np.count_nonzero((short > t0 - 3 * fs) & (short < t0)))
        rate = rates[i] if i < len(rates) else rates[-1]
        name = NAMES[i] if i < len(NAMES) else "phase"
        expected = int(round(rate * args.phase_seconds))
        nominal = fs / rate
        in_ops = np.nonzero((ops_r < t1) & (ops_f > t0))[0]
        win_r, win_f = ops_r[in_ops], ops_f[in_ops]
        dur = (win_f - win_r) / us / 1000.0
        print(f"\nPhase {i} ({name}), {rate} steps/s per axis: STEP X active {(t1 - t0) / fs:.2f} s from "
              f"{t0 / fs:.2f} s; marker burst before it: {burst} pulses (phase number + 1 = {i + 1})"
              f"{'' if burst == i + 1 else '  <-- DOES NOT MATCH the order of the phases'}")
        if len(win_r):
            print(f"  flash operations inside the phase: {len(win_r)}, marker high min {dur.min():.2f} "
                  f"mean {dur.mean():.2f} max {dur.max():.2f} ms")
        else:
            print("  flash operations inside the phase: none")
        for a in range(3):
            xa = rises[a]
            xa = xa[(xa >= t0 - int(0.2 * fs)) & (xa <= t1 + int(0.2 * fs))]
            count = len(xa)
            gaps = np.diff(xa)
            starts_g, ends_g = xa[:-1], xa[1:]
            # A gap is "inside" when some marker-high window overlaps it.
            k = np.searchsorted(win_r, ends_g, side="left")  # windows starting before the gap ends
            inside = np.zeros(len(gaps), dtype=bool)
            ok = k > 0
            # The window that started last before the gap's end overlaps it if it ends after the gap starts.
            # Earlier windows end earlier, so the last one is the only candidate.
            inside[ok] = win_f[k[ok] - 1] > starts_g[ok]
            status = "ok" if count == expected else f"MISMATCH (commanded {expected})"
            print(f"  STEP {AXES[a]}: {count} edges  {status}")
            for label, sel in (("outside a marker window", ~inside), ("inside a marker window ", inside)):
                g = gaps[sel]
                if len(g) == 0:
                    print(f"    gaps {label}: none")
                    continue
                late = int(np.count_nonzero(g > 1.5 * nominal))
                early = int(np.count_nonzero(g < 0.5 * nominal))
                print(f"    gaps {label}: {len(g)}; min {g.min() / us:.1f} max {g.max() / us:.1f} us "
                      f"(nominal {nominal / us:.1f}); over 1.5x {late}, under 0.5x {early}")
            if inside.any():
                worst = int(np.argmax(np.where(inside, gaps, 0)))
                print(f"    longest gap inside a marker window: {gaps[worst] / us / 1000.0:.3f} ms "
                      f"at {starts_g[worst] / fs:.3f} s ({gaps[worst] / nominal:.1f} periods)")


if __name__ == "__main__":
    main()
