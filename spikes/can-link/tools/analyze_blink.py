"""Check of #49 from a capture: the fatal blink of the toolhead must go on, not turn into a reboot loop.

Reads the D1 channel (toolhead marker, PB3) of a capture made by capture.py and reports the
edge intervals. With the fatal blink at 250 ms half period the pulses are 250 ms wide and the
board never resets; a reboot of the IWDG (about 1 s) shows as a pulse that ends early or as a gap.

Usage: python analyze_blink.py capture.bin [rate_hz] [half_period_ms]
"""
import sys

import numpy as np

path = sys.argv[1]
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
half_ms = float(sys.argv[3]) if len(sys.argv) > 3 else 250.0

d1 = (np.fromfile(path, dtype=np.uint8) >> 1) & 1
edges = np.nonzero(np.diff(d1.astype(np.int8)))[0]
# sigrok leaves a burst of spurious transitions in the last samples of a capture (seen on the
# bench in the last microseconds); they are not the board's, so edges in the last 0.1 ms go.
edges = edges[edges < len(d1) - int(0.0001 * rate)]
print(f"{path}: {len(d1) / rate:.1f} s, D1 edges {len(edges)}")
if len(edges) < 3:
    print("too few edges: no blink seen (the toolhead did not reach the fatal blink)")
    sys.exit(1)

# The first edge after the capture starts and the last one before it ends bound partial pulses.
widths_ms = np.diff(edges) / rate * 1e3
inner = widths_ms[1:-1] if len(widths_ms) > 2 else widths_ms
print(f"pulse widths (ms): min {inner.min():.2f} mean {inner.mean():.2f} max {inner.max():.2f} over {len(inner)} pulses")
span_s = (edges[-1] - edges[0]) / rate
bad = [w for w in inner if abs(w - half_ms) > 0.05 * half_ms]
print(f"blink span {span_s:.1f} s; pulses off {half_ms:.0f} ms by more than 5%: {len(bad)}")
if span_s >= 5.0 and not bad:
    print("steady blink for 5 s or more with no early end -> no watchdog reset")
    sys.exit(0)
print("blink broken or shorter than 5 s -> check for a reset (a pulse ending early, or a gap)")
sys.exit(1)
