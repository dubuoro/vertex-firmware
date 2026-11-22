"""Record the analyser with sigrok-cli into a raw file: one byte per sample, bit n = channel Dn.

Same method and file format as spikes/step-generation/tools/capture.py, with this spike's
channel map:
  D0 main marker (GPIO 2)   D1 toolhead marker / pulse train (PA13)
  D2 CAN_TX (GPIO 14)       D3 CAN_RX (GPIO 21)       ground to ground

Usage: python capture.py [seconds] [rate_hz] [name] [out_dir]
Start it, then reset both boards (or start the toolhead first, then reset the main board).
Raw captures stay in captures/ next to this spike and are not committed.

A sample rate of 24 MHz resolves 0.04 us per edge; 10 minutes of it is 14 GB, so use 8 MHz for
a full 10-minute clock run (4.8 GB) or a shorter window at 24 MHz. Check the printed wall clock
against the samples: a capture that took longer than its samples lost data (as in #12).
"""
import datetime
import pathlib
import subprocess
import sys
import time

SIGROK = r"C:\Program Files\sigrok\sigrok-cli\sigrok-cli.exe"

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
rate = int(float(sys.argv[2])) if len(sys.argv) > 2 else 8_000_000
name = sys.argv[3] if len(sys.argv) > 3 else "clock"

# Optional 4th argument: output directory, for a disk with room (10 minutes at 8 MHz is 4.8 GB).
out_dir = pathlib.Path(sys.argv[4]) if len(sys.argv) > 4 else pathlib.Path(__file__).resolve().parent.parent / "captures"
out_dir.mkdir(exist_ok=True)
stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
out = out_dir / f"{name}-{stamp}-{rate // 1000}kHz.bin"

samples = int(seconds * rate)
print(f"recording {samples} samples ({seconds} s at {rate} Hz) to {out}", flush=True)
t_start = time.time()
subprocess.run(
    [SIGROK, "-d", "fx2lafw", "--config", f"samplerate={rate}",
     "--samples", str(samples), "-O", "binary", "-o", str(out)],
    check=True,
)
wall = time.time() - t_start
print(f"wall clock {wall:.1f} s for {seconds:.1f} s of samples"
      + ("" if wall < seconds + 4 else "  <-- LONGER THAN THE SAMPLES, data was dropped"))
size = out.stat().st_size
print(f"done: {size} bytes, asked {samples}" + ("" if size >= samples else "  <-- SHORT, samples were lost"))
