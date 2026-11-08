"""Log the board's console to a file and stdout. Opening the port resets the board.

Usage: python console_log.py <port> <seconds> <out.txt>
"""
import sys
import time

import serial

port, seconds, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
with serial.Serial(port, 115200, timeout=0.2) as s, open(out, "w", encoding="utf-8") as f:
    s.dtr = False
    s.rts = True   # hold in reset, then release: a clean restart
    time.sleep(0.1)
    s.rts = False
    end = time.time() + seconds
    while time.time() < end:
        line = s.readline().decode("utf-8", "replace")
        if line:
            sys.stdout.write(line)
            f.write(line)
            f.flush()
