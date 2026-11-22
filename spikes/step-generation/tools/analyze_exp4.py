"""Fail-safe analysis of an experiment 4 capture (see capture.py for the channel map).

Usage: python analyze_exp4.py <capture.bin> <rate_hz> [--quiet-us 500] [--max-events N]

Marker conventions of src/exp4/main.cpp (the marker is the time reference of every event):
  pulses of about 20 us, back to back  a burst of N is the group id (1, 2 = part A underrun with the
                                       last committed byte STEP low / HIGH; 3 to 18 = part B e-stop,
                                       see GROUPS below)
  high for about 3 ms                  an abort or underrun event: rises in the same critical
                                       section or interrupt that starts the event
  high for about 1 ms                  a restart: rises in the critical section that starts the stream
For each abort or underrun marker rise the script prints, per STEP axis, the time to the last STEP
edge, the number of edges after the stream went quiet, the width of the last pulse and the pad
level it rests at. For each restart it prints DIR setup and hold per axis and the edge count of
the restarted move. The summary judges criterion 4 (last STEP edge within 100 us of the marker,
part B) and criterion 5 (DIR at least 2 us before the next STEP and 2 us after the previous one).

Streams the file in chunks and keeps only the edges near marker events, so a capture of several
GB needs little memory. Prints text only. The thresholds below are the issue's criteria; the
script does not know what the firmware measured on chip.
"""
import argparse
import sys


STEP_CH, DIR_CH, EN_CH, MARKER_CH = [0, 2, 4], [1, 3, 5], 6, 7
AXES = "XYZ"
R = 40_000
STOP_LIMIT_US = 100.0       # criterion 4: last STEP edge after the marker
DIR_LIMIT_US = 2.0          # criterion 5: DIR setup and hold
PULSE_US = 2.0              # nominal STEP width (4 ticks at 2 MHz)
SHORT_PULSE_US = 1.8        # below this the last pulse counts as cut short
GROUP_PULSE_US = 100.0      # marker pulses shorter than this belong to a group id burst
ABORT_MIN_US = 2000.0       # marker pulses longer than this are an abort or underrun event
LEAD_US = 5000.0            # edges kept before each marker rise
MAX_WINDOW_S = 0.5          # ... and after, at most
MODES = ["force-first", "lcd-first", "dma-first", "lcd-reset"]
CHUNK = 1 << 24


def group_info(g):
    """(label, steps/s of the move) for a group id, as in runPartB / experimentTask."""
    if g in (1, 2):
        return ("A underrun, last byte STEP " + ("HIGH" if g == 2 else "low"), R)
    if g is not None and 3 <= g <= 18:
        i = g - 3
        ctx = "task" if i < 8 else "isr"
        rate = R if (i // 4) % 2 == 0 else 2 * R
        return (f"B e-stop from {ctx} at {rate} steps/s, {MODES[i % 4]}", rate)
    return (f"unknown group {g}", R)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("capture", help="raw capture, one byte per sample, bit n = channel Dn")
    ap.add_argument("rate_hz", type=float, help="sample rate of the capture")
    ap.add_argument("--quiet-us", type=float, default=500.0,
                    help="a gap longer than this in the STEP edges is the end of the stream")
    ap.add_argument("--max-events", type=int, default=0, help="stop printing per-event lines after N")
    args = ap.parse_args()
    global np
    try:
        import numpy as np
    except ImportError:
        sys.exit("numpy is required: pip install -r requirements-dev.txt, or pip install numpy")
    fs = args.rate_hz
    path = args.capture
    us = fs / 1e6
    quiet = args.quiet_us * us

    n = len(np.memmap(path, dtype=np.uint8, mode="r"))
    print(f"{path}: {n} samples, {n / fs:.1f} s at {fs / 1e6:g} MHz")
    if fs < 8e6:
        print("WARNING: below 8 MHz the 2 us pulse and DIR margins cannot be judged")

    def chunks():
        with open(path, "rb") as f:
            pos = 0
            while pos < n:
                c = np.frombuffer(f.read(min(CHUNK, n - pos)), dtype=np.uint8)
                if len(c) == 0:
                    return
                yield pos, c
                pos += len(c)

    def edges(c, pos, ch, prev):
        b = ((c >> ch) & 1).astype(np.int8)
        d = np.diff(np.concatenate(([prev], b)))
        return np.nonzero(d == 1)[0] + pos, np.nonzero(d == -1)[0] + pos, int(b[-1])

    # Pass 1: marker pulses and the DRIVER_ENABLE level.
    m_rise, m_fall, prev, en_tr, en_prev, en_low = [], [], 0, 0, None, 0
    for pos, c in chunks():
        r, f, prev = edges(c, pos, MARKER_CH, prev)
        m_rise += list(r)
        m_fall += list(f)
        en = ((c >> EN_CH) & 1).astype(np.int8)
        en_low += int(np.count_nonzero(en == 0))
        en_tr += int(np.count_nonzero(np.diff(en))) + (0 if en_prev is None else int(en[0] != en_prev))
        en_prev = int(en[-1])
    if m_fall and m_rise and m_fall[0] < m_rise[0]:
        m_fall = m_fall[1:]
    pulses = list(zip(m_rise, m_fall))
    print(f"DRIVER_ENABLE (D6): {en_tr} transitions, {en_low} samples low "
          f"{'(held high, as required)' if en_tr == 0 and en_low == 0 else '  <-- NOT held high'}")

    # Group ids and events.
    events, group, burst, last_fall = [], None, 0, None
    for r, f in pulses:
        dur = (f - r) / us
        if dur < GROUP_PULSE_US:
            burst = burst + 1 if (burst and (r - last_fall) / us < GROUP_PULSE_US) else 1
            last_fall = f
            group = burst
        elif dur >= ABORT_MIN_US:
            events.append(("abort", group, r, f))
        else:
            events.append(("restart", group, r, f))
    print(f"marker: {len(pulses)} pulses; {sum(1 for e in events if e[0] == 'abort')} abort/underrun events, "
          f"{sum(1 for e in events if e[0] == 'restart')} restarts")
    if not events:
        print("no events found: wrong capture, or the marker (D7) is not connected")
        return

    # Windows around every event, from this rise to the next marker rise.
    all_rises = np.array(m_rise)
    lo, hi = [], []
    for _, _, r, _ in events:
        nxt = all_rises[np.searchsorted(all_rises, r, side="right"):]
        end = min(int(nxt[0]) if len(nxt) else n, r + int(MAX_WINDOW_S * fs))
        lo.append(max(0, r - int(LEAD_US * us)))
        hi.append(end + 1)
    lo, hi = np.array(lo), np.array(hi)
    hi_run = np.maximum.accumulate(hi)

    def keep(e):
        i = np.searchsorted(lo, e, side="right") - 1
        ok = i >= 0
        ok[ok] = e[ok] < hi_run[i[ok]]
        return e[ok]

    # Pass 2: the STEP edges (both polarities) and DIR transitions inside the windows.
    step_r = [[] for _ in range(3)]
    step_f = [[] for _ in range(3)]
    dirs = [[] for _ in range(3)]
    prevs = {ch: 0 for ch in STEP_CH + DIR_CH}
    for pos, c in chunks():
        for a in range(3):
            r, f, prevs[STEP_CH[a]] = edges(c, pos, STEP_CH[a], prevs[STEP_CH[a]])
            step_r[a].append(keep(r))
            step_f[a].append(keep(f))
            r, f, prevs[DIR_CH[a]] = edges(c, pos, DIR_CH[a], prevs[DIR_CH[a]])
            dirs[a].append(keep(np.sort(np.concatenate((r, f)))))
    cat = lambda lst: np.concatenate(lst) if lst else np.array([], dtype=np.int64)
    step_r = [cat(x) for x in step_r]
    step_f = [cat(x) for x in step_f]
    step_all = [np.sort(np.concatenate((step_r[a], step_f[a]))) for a in range(3)]
    dirs = [cat(x) for x in dirs]

    def between(arr, a, b):
        return arr[np.searchsorted(arr, a, side="left"):np.searchsorted(arr, b, side="left")]

    stats = {}   # group -> dict of lists
    shown = 0
    for idx, (kind, g, r, f) in enumerate(events):
        label, rate = group_info(g)
        st = stats.setdefault(g, {"last_us": [], "after": 0, "cut": 0, "high": 0, "n": 0, "stale": 0,
                                  "setup": [], "hold": [], "dir_none": 0, "restarts": 0,
                                  "restart_bad": 0, "label": label})
        end = int(hi[idx]) - 1
        say = args.max_events == 0 or shown < args.max_events
        if kind == "abort":
            st["n"] += 1
            tl, edges_after, cut, rest = [], 0, False, []
            for a in range(3):
                e = between(step_all[a], r, end)
                if len(e) == 0:
                    tl.append(None)
                    rest.append("-")
                    continue
                gaps = np.diff(e)
                brk = np.nonzero(gaps > quiet)[0]
                first = e[:brk[0] + 1] if len(brk) else e
                edges_after += len(e) - len(first)
                tl.append((int(first[-1]) - r) / us)
                rises_a = between(step_r[a], r, int(first[-1]) + 1)
                falls_a = between(step_f[a], r, int(first[-1]) + 1)
                level = "high" if (len(rises_a) and (len(falls_a) == 0 or falls_a[-1] < rises_a[-1])) else "low"
                rest.append(level)
                if len(rises_a):
                    fl = falls_a[falls_a > rises_a[-1]]
                    width = (int(fl[0]) - int(rises_a[-1])) / us if len(fl) else None
                    if width is None or width < SHORT_PULSE_US:
                        cut = True
                    tl[-1] = (tl[-1], width)
                else:
                    tl[-1] = (tl[-1], None)
            valid = [t[0] for t in tl if t is not None and t[0] is not None]
            last = max(valid) if valid else None
            if last is not None:
                st["last_us"].append(last)
            st["after"] += edges_after
            st["cut"] += int(cut)
            st["high"] += int("high" in rest)
            st["stale"] += int(edges_after > 0)
            if say:
                parts = []
                for a in range(3):
                    if tl[a] is None or tl[a][0] is None:
                        parts.append(f"{AXES[a]}: no edge")
                    else:
                        w = tl[a][1]
                        parts.append(f"{AXES[a]}: last edge {tl[a][0]:9.1f} us, last pulse "
                                     f"{'open' if w is None else f'{w:.2f} us'}, rests {rest[a]}")
                print(f"g{g} {kind} at {r / fs:9.4f} s: " + "; ".join(parts) +
                      f"; edges after quiet {edges_after}")
                shown += 1
        else:
            st["restarts"] += 1
            line = []
            bad = False
            lead_end = r + int(2000 * us)
            for a in range(3):
                firsts = between(step_r[a], r, lead_end)
                if len(firsts) == 0:
                    line.append(f"{AXES[a]}: no STEP")
                    bad = True
                    continue
                s0 = int(firsts[0])
                d = between(dirs[a], r - int(LEAD_US * us), s0 + 1)
                if len(d) == 0:
                    st["dir_none"] += 1
                    line.append(f"{AXES[a]}: no DIR change")
                else:
                    dch = int(d[-1])
                    setup = (s0 - dch) / us
                    before = between(step_all[a], r - int(MAX_WINDOW_S * fs), dch)
                    hold = (dch - int(before[-1])) / us if len(before) else None
                    st["setup"].append(setup)
                    if hold is not None:
                        st["hold"].append(hold)
                    bad = bad or setup < DIR_LIMIT_US or (hold is not None and hold < DIR_LIMIT_US)
                    line.append(f"{AXES[a]}: DIR setup {setup:6.2f} us, hold "
                                f"{'n/a' if hold is None else f'{hold:.1f} us'}")
            counts = []
            for a in range(3):
                e = between(step_all[a], r, end)
                gaps = np.diff(e)
                brk = np.nonzero(gaps > quiet)[0]
                first = e[:brk[0] + 1] if len(brk) else e
                counts.append(int(np.count_nonzero(np.isin(first, step_r[a]))))
            expect = rate // 20
            miscount = any(c != expect for c in counts)
            st["restart_bad"] += int(bad or miscount)
            if say:
                print(f"g{g} restart at {r / fs:9.4f} s: " + "; ".join(line) +
                      f"; STEP edges {counts[0]}/{counts[1]}/{counts[2]} (commanded {expect})"
                      + ("  <-- CHECK" if bad or miscount else ""))
                shown += 1

    print("\nSummary (criterion 4: last STEP edge within 100 us of the marker, part B;"
          " criterion 5: DIR setup and hold at least 2 us)")
    for g in sorted(stats, key=lambda x: (x is None, x)):
        st = stats[g]
        lu = st["last_us"]
        txt = f"group {g} ({st['label']}): {st['n']} events"
        if lu:
            over = sum(1 for x in lu if x > STOP_LIMIT_US)
            txt += (f"; last STEP edge after marker min {min(lu):.1f} mean {sum(lu) / len(lu):.1f} "
                    f"max {max(lu):.1f} us")
            if g is not None and g >= 3:
                txt += f"; over 100 us: {over}  {'ok' if over == 0 else 'FAIL'}"
        txt += (f"; replay/edges after quiet in {st['stale']}; cut-short or open last pulse {st['cut']};"
                f" STEP resting high {st['high']}")
        if st["restarts"]:
            su, ho = st["setup"], st["hold"]
            txt += (f"\n    restarts {st['restarts']}: DIR setup min {min(su):.2f} us" if su else
                    f"\n    restarts {st['restarts']}: no DIR setup measured")
            if ho:
                txt += f", hold min {min(ho):.1f} us"
            txt += (f"; lanes without a DIR change {st['dir_none']}; restarts to check {st['restart_bad']}"
                    f"  {'ok' if st['restart_bad'] == 0 and su and min(su) >= DIR_LIMIT_US else 'CHECK'}")
        print(txt)


if __name__ == "__main__":
    main()
