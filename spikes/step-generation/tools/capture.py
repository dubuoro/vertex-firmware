"""Record the analyser with sigrok-cli into a raw file: one byte per sample, bit n = channel Dn.

Channel map (docs/architecture/hardware.md 1.1):
  D0 STEP_X(15)  D1 DIR_X(16)  D2 STEP_Y(6)  D3 DIR_Y(7)  D4 STEP_Z(4)  D5 DIR_Z(5)
  D6 DRIVER_ENABLE(8)  D7 marker(2)

Usage: python capture.py [seconds] [rate_hz] [name]
Start it, then reset the board. Raw captures stay out of the repository (captures/ is ignored).
"""
import datetime
import pathlib
import subprocess
import sys

SIGROK = r"C:\Program Files\sigrok\sigrok-cli\sigrok-cli.exe"

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 24_000_000
name = sys.argv[3] if len(sys.argv) > 3 else "exp1"

out_dir = pathlib.Path(__file__).resolve().parent.parent / "captures"
out_dir.mkdir(exist_ok=True)
stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
out = out_dir / f"{name}-{stamp}-{rate // 1000}kHz.bin"

samples = int(seconds * rate)
print(f"recording {samples} samples ({seconds} s at {rate} Hz) to {out}", flush=True)
print("reset the board now", flush=True)
import time
t_start = time.time()
subprocess.run(
    [SIGROK, "-d", "fx2lafw", "--config", f"samplerate={rate}",
     "--samples", str(samples), "-O", "binary", "-o", str(out)],
    check=True,
)
wall = time.time() - t_start
# sigrok counts samples, not time: if the analyser drops USB buffers the run takes longer than
# the samples it delivers. Experiment 3's first captures lost whole seconds without any error.
print(f"wall clock {wall:.1f} s for {seconds:.1f} s of samples"
      + ("" if wall < seconds + 4 else "  <-- LONGER THAN THE SAMPLES, data was dropped"))
size = out.stat().st_size
# fx2lafw delivers whole USB buffers, so a few bytes more than asked is normal; fewer is a loss.
print(f"done: {size} bytes, asked {samples}"
      + ("" if size >= samples else "  <-- SHORT, samples were lost"))
