"""Logs the console of the board across its resets: log.py PORT SECONDS OUT [STOP_TEXT].

The port disappears for a moment at every reset of the USB serial/JTAG, so a read error closes
it and the loop reopens it. Each line gets the host time. Stops after SECONDS or when a line
contains STOP_TEXT. The board is not reset by opening the port.
"""
import sys
import time

import serial

port, seconds, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
stop_text = sys.argv[4] if len(sys.argv) > 4 else None
end = time.time() + seconds
link = None
pending = b""
with open(out, "w", encoding="utf-8", errors="replace") as log:
    while time.time() < end:
        if link is None:
            try:
                link = serial.Serial(port, 115200, timeout=0.2, dsrdtr=False, rtscts=False)
                link.dtr = False
                link.rts = False
            except (serial.SerialException, OSError):
                time.sleep(0.2)
                continue
        try:
            data = link.read(4096)
        except (serial.SerialException, OSError):
            link.close()
            link = None
            log.write(f"{time.time():.3f} [port lost]\n")
            log.flush()
            continue
        pending += data
        while b"\n" in pending:
            line, pending = pending.split(b"\n", 1)
            text = line.decode("utf-8", errors="replace").rstrip("\r")
            log.write(f"{time.time():.3f} {text}\n")
            log.flush()
            if stop_text and stop_text in text:
                end = 0
