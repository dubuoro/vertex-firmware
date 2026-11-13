"""Analyse a CAN link spike capture (issue #19): clock offset and jitter (L2) or stop latency (L4).

Usage:
    python analyze_clock.py <capture.bin> [rate_hz] [--mode clock|loss] [--skip-s S] [--period-ms MS]

The capture is the raw file written by capture.py (or `sigrok-cli -O binary`): one byte per
sample, bit n = channel Dn, the format the step-generation spike's scripts read.

Channel map:
    D0 main-board marker (GPIO 2)      D1 toolhead marker / pulse train (PA13)
    D2 CAN_TX (GPIO 14)                D3 CAN_RX (GPIO 21)          ground

--mode clock (default): pairs each rising edge on D0 with the nearest rising edge on D1 and
    prints the offset (D1 minus D0, positive = toolhead later) as min, mean, max, standard
    deviation, drift over the capture, against criterion 2 of issue #19.
--mode loss: for each rising edge on D0 (the last frame of a run phase) measures the time to the
    last pulse on D1 before the silence, counts pulses that should not exist, and checks that
    the train stays off until the resume, against criterion 4.

The pass values come from shared/can_link_config.hpp (the issue's proposals, not confirmed by the
owner); this script prints the measures and the comparison, and decides nothing beyond that.

Standard library only, so it runs with any Python 3. A capture is streamed in chunks: the edges
are found with bytes.translate and bytes.find, which run at C speed, so a multi-gigabyte file
takes seconds to tens of seconds per channel.
"""
import argparse
import bisect
import math
import pathlib
import re
import sys

CONFIG = pathlib.Path(__file__).resolve().parent.parent / "shared" / "can_link_config.hpp"
CHUNK = 1 << 26  # bytes per read


def config_value(name):
    text = CONFIG.read_text(encoding="utf-8")
    m = re.search(r"constexpr\s+\w+\s+" + re.escape(name) + r"\s*=\s*([0-9']+)\s*;", text)
    if not m:
        sys.exit(f"{CONFIG}: constant {name} not found; the script and the header are out of step")
    return int(m.group(1).replace("'", ""))


def load_edges(path, channels):
    """(samples, rises, falls): sample indices of the edges of each channel, from one streamed pass."""
    tables = {c: bytes((i >> c) & 1 for i in range(256)) for c in channels}
    rises = {c: [] for c in channels}
    falls = {c: [] for c in channels}
    prev = {c: None for c in channels}
    pos = 0
    with open(path, "rb") as f:
        while True:
            chunk = f.read(CHUNK)
            if not chunk:
                break
            for c in channels:
                bits = chunk.translate(tables[c])
                base = pos
                if prev[c] is not None:
                    bits = bytes((prev[c],)) + bits
                    base = pos - 1
                for pattern, out in ((b"\x00\x01", rises[c]), (b"\x01\x00", falls[c])):
                    i = bits.find(pattern)
                    while i != -1:
                        out.append(base + i + 1)
                        i = bits.find(pattern, i + 1)
                prev[c] = bits[-1]
            pos += len(chunk)
    return pos, rises, falls


def mean(v):
    return sum(v) / len(v)


def std(v):
    m = mean(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / len(v))


def ptp(v):
    return max(v) - min(v)


def describe(label, v):
    return (f"{label}: n={len(v)} min {min(v):.3f} mean {mean(v):.3f} max {max(v):.3f} "
            f"std {std(v):.3f} p-p {ptp(v):.3f} us")


def linear_fit(x, y):
    mx, my = mean(x), mean(y)
    sxx = sum((a - mx) ** 2 for a in x)
    slope = sum((a - mx) * (b - my) for a, b in zip(x, y)) / sxx if sxx else 0.0
    return slope, my - slope * mx


def verdict(ok):
    return "within" if ok else "NOT within"


def analyse_clock(path, fs, skip_s, period_ms):
    max_offset = config_value("CRIT2_MAX_OFFSET_US")
    max_jitter = config_value("CRIT2_MAX_JITTER_US")
    duration_crit = config_value("CRIT2_DURATION_S")
    pulse_us = config_value("L2_MARKER_PULSE_US")
    n, rises, falls = load_edges(path, [0, 1])
    print(f"{path}: {n} samples, {n / fs:.1f} s at {fs / 1e6:g} MHz (1 sample = {1e6 / fs:.3f} us)")
    for ch, name in ((0, "D0 main marker (GPIO 2)"), (1, "D1 toolhead marker (PA13)")):
        if not rises[ch]:
            sys.exit(f"no rising edge on {name}: not connected, or the firmware was not running during the capture")
    t0 = [i / fs for i in rises[0]]
    t1 = [i / fs for i in rises[1]]
    print(f"edges: D0 {len(t0)} rising, D1 {len(t1)} rising; expected one per {period_ms:g} ms on each")
    for ch, t in ((0, t0), (1, t1)):
        if len(t) > 1:
            p = [(b - a) * 1e3 for a, b in zip(t, t[1:])]
            print(f"  D{ch} period ms: min {min(p):.4f} mean {mean(p):.4f} max {max(p):.4f}")
        k = min(len(falls[ch]), len(rises[ch]))
        w = [(f - r) / fs * 1e6 for r, f in zip(rises[ch][:k], falls[ch][:k])]
        if w and min(w) >= 0:
            print(f"  D{ch} pulse width us: min {min(w):.2f} mean {mean(w):.2f} max {max(w):.2f} (the main marker is {pulse_us} us by design)")

    # Pair every D0 edge with the nearest D1 edge, accepted within half a marker period.
    half = period_ms * 1e-3 / 2
    pairs = []
    unmatched = 0
    for t in t0:
        j = bisect.bisect_left(t1, t)
        cands = [t1[k] for k in (j - 1, j) if 0 <= k < len(t1)]
        best = min(cands, key=lambda x: abs(x - t))
        if abs(best - t) <= half:
            pairs.append((t, (best - t) * 1e6))
        else:
            unmatched += 1
    print(f"paired {len(pairs)} of {len(t0)} D0 edges within +-{half * 1e3:g} ms; unmatched {unmatched}"
          + ("  <-- the toolhead marker was missing for these" if unmatched else ""))
    if len(pairs) < 10:
        sys.exit("too few pairs to analyse")
    tt_all = [p[0] for p in pairs]
    off_all = [p[1] for p in pairs]
    print("\nfirst offsets (us), the estimator's warm-up:", ", ".join(f"{v:.1f}" for v in off_all[:8]))

    keep = [(t, o) for t, o in pairs if t - tt_all[0] >= skip_s]
    if len(keep) < 10:
        sys.exit(f"--skip-s {skip_s:g} leaves too little of the capture ({tt_all[-1] - tt_all[0]:.1f} s)")
    tt = [t - keep[0][0] for t, _ in keep]
    o = [v for _, v in keep]
    span = tt[-1]
    print(f"\nafter skipping the first {skip_s:g} s ({len(o)} pairs over {span:.1f} s):")
    print("  " + describe("offset", o))
    slope, intercept = linear_fit(tt, o)
    resid = [v - (slope * t + intercept) for t, v in zip(tt, o)]
    print(f"  drift: {slope:.4f} us/s ({slope:.2f} ppm), {slope * span:.2f} us over the {span:.0f} s analysed")
    print("  " + describe("offset about its linear trend", resid))

    print("\nmean offset per 60 s block (us):")
    block = 0
    while block * 60 <= span:
        sel = [v for t, v in zip(tt, o) if 60 * block <= t < 60 * (block + 1)]
        if sel:
            print(f"  {60 * block:5d}-{60 * (block + 1):5d} s: mean {mean(sel):8.3f} min {min(sel):8.3f} max {max(sel):8.3f}  ({len(sel)} pairs)")
        block += 1

    worst = max(abs(v) for v in o)
    print(f"\ncriterion 2 as proposed (offset <= {max_offset} us, jitter <= {max_jitter} us, over {duration_crit} s; "
          "the owner has not confirmed the values or the definitions):")
    print(f"  offset, max |offset| over all pairs: {worst:.3f} us -> {verdict(worst <= max_offset)}")
    print(f"  offset, |mean|: {abs(mean(o)):.3f} us -> {verdict(abs(mean(o)) <= max_offset)}")
    print(f"  jitter, p-p about the linear trend: {ptp(resid):.3f} us -> {verdict(ptp(resid) <= max_jitter)}")
    print(f"  jitter, raw p-p of the offset: {ptp(o):.3f} us -> {verdict(ptp(o) <= max_jitter)}")
    print(f"  jitter, 6 sigma about the trend: {6 * std(resid):.3f} us")
    print(f"  duration analysed {span:.0f} s of the proposed {duration_crit} s -> "
          + ("reached" if span >= duration_crit else "SHORTER than the criterion"))
    print(f"  resolution of this capture: +-{0.5e6 / fs:.3f} us per edge. The analyser's sampling clock is not "
          "locked to either board: its own crystal error shows as drift here.")


def analyse_loss(path, fs):
    timeout_ms = config_value("L4_TIMEOUT_MS")
    stop_crit_ms = config_value("CRIT4_STOP_WITHIN_MS")
    no_resume_s = config_value("L4_NO_RESUME_S")
    n, rises, falls = load_edges(path, [0, 1])
    print(f"{path}: {n} samples, {n / fs:.1f} s at {fs / 1e6:g} MHz (1 sample = {1e6 / fs:.3f} us)")
    if not rises[0]:
        sys.exit("no rising edge on D0 (main marker, GPIO 2): not connected, or the script did not reach a silence phase")
    if not rises[1]:
        sys.exit("no pulse on D1 (PA13): not connected, or the toolhead never resumed")
    m_rise = [i / fs for i in rises[0]]
    m_fall = [i / fs for i in falls[0]]
    p_rise = [i / fs for i in rises[1]]
    p_fall = [i / fs for i in falls[1]]
    gap_s = 0.003  # no pulse for this long (six pulse periods) counts as the train having stopped
    print(f"D0 rising edges (last frame of a run phase): {len(m_rise)}; D1 pulses: {len(p_rise)}")
    print(f"timeout in the firmware {timeout_ms} ms; criterion 4 as proposed: stop within {stop_crit_ms} ms "
          "(equal to the timeout: the stop cannot come before it, so the result is decided by microseconds)\n")
    all_ok = True
    for k, t0 in enumerate(m_rise, start=1):
        t_fall = next((t for t in m_fall if t > t0), None)
        window_end = t_fall if t_fall is not None else t0 + 2.0
        before = [t for t in p_rise if t0 - 0.1 < t <= t0]
        after = [t for t in p_rise if t0 < t < window_end]
        # The train: pulses closer than gap_s belong to it; the first longer gap ends it.
        last_idx = len(after) - 1
        for i in range(len(after) - 1):
            if after[i + 1] - after[i] >= gap_s:
                last_idx = i
                break
        if after:
            last_pulse = after[last_idx]
            stale = len(after) - (last_idx + 1)
        else:
            last_pulse, stale = (before[-1] if before else None), 0
        if last_pulse is None:
            print(f"cycle {k}: no pulse around the marker")
            all_ok = False
            continue
        last_fall = next((t for t in p_fall if t >= last_pulse), float("nan"))
        lat_rise = (last_pulse - t0) * 1e3
        lat_fall = (last_fall - t0) * 1e3
        print(f"cycle {k}: marker at {t0:.4f} s; last pulse rises {lat_rise:.3f} ms and ends {lat_fall:.3f} ms after it; "
              f"pulses after the stop and before the marker fell: {stale}")
        if t_fall is not None:
            first_after = next((t for t in p_rise if t > t_fall), None)
            if first_after is not None:
                gap = first_after - t_fall
                ok_c = gap >= no_resume_s - 0.05
                print(f"         first pulse after frames came back (marker fall): {gap:.3f} s later; phase C is {no_resume_s} s long "
                      f"-> {'stayed stopped until the resume' if ok_c else 'A PULSE CAME BEFORE THE RESUME'}")
                all_ok &= ok_c
            else:
                print("         no pulse after the marker fell: the toolhead never resumed (or the capture ended in phase C)")
        within = lat_fall <= stop_crit_ms
        all_ok &= within and stale == 0
        print(f"         stop latency (end of last pulse) {lat_fall:.3f} ms against {stop_crit_ms} ms as proposed -> {verdict(within)}; "
              f"stale pulses {stale} -> {'none' if stale == 0 else 'STALE PULSES PLAYED'}")
    print("\nsummary: " + ("every cycle within the proposed limits" if all_ok else "at least one cycle outside the proposed limits")
          + " (as proposed; the owner has not confirmed the values)")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("capture", nargs="?", help="raw capture file (one byte per sample, bit n = Dn)")
    ap.add_argument("rate", nargs="?", type=float, default=24e6, help="sample rate in Hz (default 24e6)")
    ap.add_argument("--mode", choices=("clock", "loss"), default="clock")
    ap.add_argument("--skip-s", type=float, default=20.0, help="seconds of estimator warm-up left out of the statistics (clock mode)")
    ap.add_argument("--period-ms", type=float, default=config_value("L2_MARKER_PERIOD_US") / 1000.0,
                    help="marker period in ms (default from shared/can_link_config.hpp)")
    args = ap.parse_args()
    if not args.capture:
        ap.print_usage(sys.stderr)
        sys.exit("no capture given. Record one with tools/capture.py (README, 'Capture and analysis'); nothing to analyse")
    path = pathlib.Path(args.capture)
    if not path.is_file():
        sys.exit(f"capture not found: {path}")
    if path.stat().st_size < 1000:
        sys.exit(f"capture too small to be a recording: {path} ({path.stat().st_size} bytes)")
    if args.mode == "clock":
        analyse_clock(str(path), args.rate, args.skip_s, args.period_ms)
    else:
        analyse_loss(str(path), args.rate)


if __name__ == "__main__":
    main()
