"""Send a G-code file to the main board, one line for each `ok`.

    python tools/send_gcode.py COM5 part.gcode

It moves the machine. Ctrl-C sends M25, which brakes the move and holds it.
"""

import sys
import time

# The board drops a longer line without an answer (IConsole, 96 bytes with the terminator).
MAX_LINE = 95


class SendError(Exception):
    pass


def prepare(lines):
    """The lines to send: no comments, no blanks."""
    out = []
    for number, raw in enumerate(lines, 1):
        line = raw.split(";", 1)[0].strip()
        if not line:
            continue
        if len(line) > MAX_LINE:
            # The outline of an object, which the firmware ignores anyway.
            if line.upper().startswith("EXCLUDE_OBJECT_"):
                continue
            raise SendError(f"file line {number} is over {MAX_LINE} characters")
        out.append(line)
    return out


def send(lines, write, read, say):
    """`read` returns the next line of the board; an error reply raises SendError."""
    for number, line in enumerate(lines, 1):
        write(line)
        while True:
            reply = read()
            if reply == "ok":
                break
            if reply.startswith("!!"):
                raise SendError(f"line {number} ({line}): {reply}")
            if reply.startswith("//") or reply.startswith(("X:", "FIRMWARE_NAME:")):
                say(reply)


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    import serial  # part of the PlatformIO install; the tests do not need it

    with open(argv[2], encoding="utf-8", errors="replace") as file:
        lines = prepare(file)
    port = serial.Serial()
    port.port = argv[1]
    # DTR and RTS low: opening the port must not reset the board.
    port.dtr = False
    port.rts = False
    port.open()

    def write(line):
        port.write((line + "\n").encode("ascii", errors="replace"))

    def read():
        # No timeout: homing and M400 answer when the machine is done.
        return port.readline().decode("ascii", errors="replace").strip()

    start = time.monotonic()
    try:
        port.reset_input_buffer()
        send(lines, write, read, print)
    except KeyboardInterrupt:
        write("M25")
        print("stopped: M25 sent")
        return 1
    except SendError as error:
        print(error)
        return 1
    finally:
        port.close()
    seconds = time.monotonic() - start
    print(f"{len(lines)} lines in {seconds:.1f} s, {len(lines) / seconds:.0f} lines/s")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
