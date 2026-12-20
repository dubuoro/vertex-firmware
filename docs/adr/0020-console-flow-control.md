# 0020. The console takes one line at a time and answers when it is taken

Status: Accepted
Date: 2026-12-20
Related: #173, [state](../architecture/state.md) §3

## Context

A G-code file sends lines faster than the machine runs them, and `M400`, `G4`, `M84` and `G28`
have to wait for the moves before them. A line refused because the queue is full is lost unless the
sender repeats it.

## Decision

The board holds one line until it can run it and answers `ok` then. The sender waits for the `ok`
before the next line. While a line waits, the console is still read: `M112`, `M25` and `M24` act at
once and any other line is refused with `!! busy`. Nothing blocks: the state task looks at the held
line on each pass.

## Alternatives

- **A window of lines buffered on the board.** Fewer round trips, at the cost of RAM, a sender of
  its own and rules for the buffered lines on a pause or an error. It can be added later without
  changing the commands.
- **`busy` and the sender repeats the line.** Least code on the board, but the senders of printers
  do not expect it.

## Consequences

- Each line costs a round trip over USB. The lines per second reached are measured on the bench.
- Line numbers and checksums are not read, so a sender that requires them does not work.
- `tools/send_gcode.py` is the sender.
