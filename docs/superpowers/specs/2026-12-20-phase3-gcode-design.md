# Phase 3: G-code and commands

Date: 2026-12-20. Status: accepted.

The files come from OrcaSlicer with the Klipper G-code flavour. `M73`, `SET_PRESSURE_ADVANCE` and
`EXCLUDE_OBJECT_*` are ignored and reported, as the temperature lines are.

## Intent

The XYZ motion of a sliced file runs on the machine from the serial console, so that the planner
meets real G-code before the web interface and the job storage are built on it.

## Goals

- A sliced file is accepted line by line without editing.
- No line is lost when the queue is full or a command has to wait.
- `M112` and `M25` act at once, also while another line waits.
- #130 is closed: short segments do not starve the step stream.

## Not goals

- Extrusion (phase 6), heaters and fans (phase 7), files on the SD card and job state (phase 8),
  web (phase 4).
- Line numbers and checksums (`N... *cs`). Hosts that require them are not supported.
- `PAUSE`, `RESUME`, `CANCEL_PRINT`, macros, arcs (`G2`, `G3`).

## Approaches

| Question                    | Chosen                        | Rejected                                                    |
| --------------------------- | ----------------------------- | ----------------------------------------------------------- |
| Scope                       | What a sliced file needs      | Console commands only                                       |
| `E`, temperature, fan lines | Accepted, ignored, reported   | Refused; a dry-run mode switched on by a command            |
| Flow control                | One line held, `ok` when done | A window of lines on the board; `busy` and the host repeats |

## Commands

| Command                                  | Behaviour                                                      |
| ---------------------------------------- | -------------------------------------------------------------- |
| `G0`, `G1`                               | `F` is modal; a line with `F` alone is valid; `E` is ignored   |
| `G28`                                    | As now, after the moves before it end; clears the `G92` offset |
| `G90`, `G91`                             | Absolute or relative X, Y, Z                                   |
| `G92`                                    | Offset of X, Y, Z; `E` is ignored. Limits stay in machine mm   |
| `G21`, `M82`, `M83`                      | `ok`, no effect                                                |
| `G4`                                     | Waits for the moves to end, then `P` ms or `S` s               |
| `M400`                                   | `ok` when the moves have ended                                 |
| `M84`, `M18`                             | After the moves: drivers off, homed marks cleared              |
| `M114`, `M115`                           | Position in file coordinates; firmware name and build ID       |
| `M204`, `SET_VELOCITY_LIMIT`, `M220`     | Job limits and speed factor, held at the configured ceiling    |
| `M104`, `M105`, `M106`, `M107`           | Ignored, reported                                              |
| `M109`, `M140`, `M190`                   | Ignored, reported                                              |
| `M24`, `M25`, `M112`, `M998`, `M999`     | As now                                                         |

- Any other command is refused.
- An ignored line is answered with `// ignored: <word>` and then `ok`. An ignored `E` is reported
  once, at the first one after boot.
- `M204`, `SET_VELOCITY_LIMIT` and `M220` follow [configuration](../../architecture/configuration.md)
  §4: they reach the planner in order with the moves, are reset to the configured values at reset,
  and a limited request is reported. `M201` and `M203` are not in this phase.

## Flow control

- A line is answered `ok` when it is taken: a move when it is in the queue, a waiting command when
  its wait has ended.
- The board holds one line. While it does, `M112`, `M25` and `M24` are run as they arrive, and any
  other line is refused with `!! busy`. The host counts one `ok` for each of these three lines.
- An e-stop, a lost driver or a failed homing drops the held line and reports the cause.
- A line over the console capacity is discarded without an answer, so the sender removes comments
  before sending.

## Structure

- `lib/gcode` holds the parser and the modal state (mode, feed, offset, speed factor) and gives
  absolute machine targets. It stays free of hardware and is tested on the host.
- `app::MainBoard` executes the result and holds the waiting line. Nothing blocks.
- `tools/send_gcode.py` sends a file: comments removed, one line, wait for `ok`, stop on `!!`.
- `docs/architecture/state.md` §3 changes where a line refused today is held instead.

## #130

A host test with the shortest segments of a sliced file, at the 1 ms pass of the motion context,
comes first. The remedy (a larger margin or a bounded feed) is chosen from its result and is not
decided here.

## Exit criteria

| Criterion                                                                                          | Where |
| -------------------------------------------------------------------------------------------------- | ----- |
| Every command of the table has a test, including its refusals                                      | host  |
| A real sliced file runs to the end: exact final position and step count, no refused line           | host  |
| With the queue full and during a wait, no line is lost, and `M112` and `M25` act in the same pass  | host  |
| Short segments do not starve the step stream (#130)                                                | host  |
| The same file is sent by `tools/send_gcode.py` and ends; homing afterwards finds the same position | bench |
| Lines per second reached over USB are measured and compared with what the file asks for            | bench |

The bench rows move the machine and need approval.
