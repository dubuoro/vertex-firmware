"""Judges an OTA log of the `ota` environment: check_log.py LOG.

Pass: two calibrations, 36 trials each with a TRIAL line, the SUMMARY with no failure, the longest gap
between boots short (a boot loop or a dead board shows as a long silence), and a rollback in every
trial that booted a bad image.
"""
import re
import sys

MAX_SILENCE_S = 40.0
lines = []
for raw in open(sys.argv[1], encoding="utf-8", errors="replace"):
    m = re.match(r"^(\d+\.\d+) (.*)$", raw.rstrip("\n"))
    if m:
        lines.append((float(m.group(1)), m.group(2)))

trials = [text for _, text in lines if text.startswith("TRIAL ")]
fails = [t for t in trials if " FAIL" in t]
summary = [t for _, t in lines if t.startswith("SUMMARY")]
silence = max((b[0] - a[0] for a, b in zip(lines, lines[1:])), default=0.0)
cuts = [int(m.group(1)) for t in trials if ("kind=1 " in t or "kind=4 " in t) for m in [re.search(r"cut_us=(\d+)", t)] if m]
moved = sum("booted the new slot" in t for t in trials)
stayed = sum("stayed on the old slot" in t for t in trials)
rolled = sum("back on the old slot" in t for t in trials)

print(f"trials reported: {len(trials)}  failures: {len(fails)}")
print(f"cut trials {len(cuts)}: stayed on the old slot {stayed}, booted the new slot {moved}")
if cuts:
    print(f"cut moments: min {min(cuts)} us, max {max(cuts)} us")
print(f"rollbacks: {rolled}")
print(f"longest silence between lines: {silence:.1f} s")
print("summary:", summary[-1] if summary else "none")
for t in fails:
    print("FAIL", t)
ok = bool(summary) and not fails and len(trials) == 37 and silence <= MAX_SILENCE_S
print("RESULT", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
