# Phase 3: G-code and commands

Status: IN PROGRESS

## Scope

The XYZ motion of a sliced file runs on the machine from the serial console, so that the planner
meets real G-code before the web interface and the job storage are built on it. The design is in
`docs/superpowers/specs/2026-12-20-phase3-gcode-design.md`; the exit criteria are in `README.md`.

In scope: the parser for the commands a sliced file needs, the flow control of the console (one line
held, `ok` when it is taken), the job limits of `M204` and `SET_VELOCITY_LIMIT` in order with the
moves, and a sender for a file (`tools/send_gcode.py`).

Out of scope: extrusion, heaters and fans, files on the SD card, the web interface, line numbers
and checksums, macros and arcs.

## Built

- The parser, the held line and the answer of each command (#172, #173; `0cb601b`, `ea9178a`).
- The job limits reach the planner in order with the moves and are held at the configured ceiling
  (#174; `bb0a502`, `a0406fd`).
- `tools/send_gcode.py` sends a file one line at a time, each waiting for its `ok`, and sends `M25`
  on an interrupt (#173; `246d89f`).
- Two G-code files, `test/data/short_segments.gcode` and `test/data/circle.gcode`, run through both
  boards on the host; the rising STEP edges are counted per axis and direction and kept as the
  reference of the bench (#130, #173; `c76edc7`).
- `vertex-bench compare` checks the step counts of a recording against that reference
  (`vertex-bench` `18bd146`).

## Status of the exit criteria

| Criterion                                             | Where | State                                                             |
| ----------------------------------------------------- | ----- | ----------------------------------------------------------------- |
| Every command of the phase has a test, with refusals  | host  | holds (#172)                                                      |
| A real sliced file runs to the end, exact position    | host  | not shown with a sliced file                                      |
| Job limits reach the planner in order, held at cap    | host  | holds (#174)                                                      |
| No line lost with a full queue; `M112`, `M25` at once | host  | holds (#173)                                                      |
| Short segments do not starve the step stream          | host  | holds (`80b578d`); also run on the bench                          |
| The file is sent and ends; homing finds the position  | bench | the file ends; the spread of the homing is accepted for the phase |
| Lines per second over USB, against what a file asks   | bench | measured; the rate asked is not computed                          |

## Measurements

Setup (2026-12-21): both boards on the `-bench` images of `main` at `b2f89e6`, build identifier
`0x2F41521B`; main board `esp32s3-bench`, toolhead `stm32g0-bench` over DFU behind Katapult. The
console is `COM5`. STEP and DIR of X, Y and Z are captured on the analyser (Saleae clone, `fx2lafw`,
8 MHz) with `vertex-bench` `f64bcf1`; channels D0 to D5 as in `bench.toml`. The steps per millimetre
are 80, 80 and 400 (confirmed against the stored configuration), X inverted. Raw recordings and logs
are in `D:\vertex-backups\20261221-bench`.

Idle, 4.76 s, all channels: no step, no violation, no glitch, capture intact.

### Step counts against the host reference

Rising STEP edges per axis and direction, counted at the pins, against the counts of the host test
for the same file (`vertex-bench compare`).

| File             | Runs | X fwd / rev   | Y fwd / rev | Z fwd / rev | Difference |
| ---------------- | ---- | ------------- | ----------- | ----------- | ---------- |
| `short_segments` | 1    | 800 / 0       | 800 / 400   | 0 / 0       | 0 steps    |
| `circle`         | 3    | 12000 / 12000 | 9600 / 9600 | 80 / 80     | 0 steps    |
| `circle_slow`    | 3    | 12000 / 12000 | 9600 / 9600 | 80 / 80     | 0 steps    |

- `circle_slow` is `circle` with `M204 S500` on its first line. The acceleration does not change a
  step count.
- E is zero in every reference: the parser drops `E` and the stream of the main board does not
  carry it.
- Every capture was intact. The contract of the signal (pulse width, DIR setup) showed no
  violation. One capture (`slowc5`) counted one glitch (a pulse under 500 ns) near X 89.6,
  Y 65 mm; the other eleven showed none, and the counts matched. The channel was not recorded and
  the cause is not known.

### Lines per second

| File             | Lines | Time  | Rate        |
| ---------------- | ----- | ----- | ----------- |
| `short_segments` | 1201  | 1.2 s | 961 lines/s |
| `circle`         | 365   | 1.5 s | 236 lines/s |

- Measured by `tools/send_gcode.py` from the first write to the last `ok`, with a clock of about
  16 ms resolution. No line was refused, no `!!` was answered and the board did not restart.
- The `ok` of the last line comes when the line is taken, not when the move ends.
- A `G28` is answered at once and the following `M400` returns when the homing ends: 7.5 s.
- The rate that these files ask for was not computed.

### Homing after a file

Net steps of a `G28` (forward minus reverse) counted by the analyser, started from the position the
firmware holds after the file. X and Y at 80 steps/mm, Z at 400.

| Before the `G28`                            | X   | Y   | Z   |
| ------------------------------------------- | --- | --- | --- |
| Another `G28`                               | +1  | 0   | +1  |
| `circle`, acceleration of the configuration | +21 | +1  | 0   |
| `circle`, acceleration of the configuration | +2  | -10 | -1  |
| `circle`, acceleration of the configuration | 0   | +9  | -1  |
| `circle_slow`, `M204 S500`                  | +1  | +1  | 0   |
| `circle_slow`, `M204 S500`                  | +1  | +2  | 0   |
| `circle_slow`, `M204 S500`                  | 0   | -4  | 0   |

- Every circle ended with a net of zero steps on every axis at the pins, so the difference is
  between the position commanded and the position of the machine.
- After a `G28`, the next one closes within one step. After a circle at the acceleration of the
  configuration the homing needed up to 21 steps in X (0.26 mm) and 10 in Y (0.125 mm), with a sign
  that changed between runs. At 500 mm/s^2 it needed at most 1 step in X and 4 in Y.
- Three runs in each condition. A backlash of the belts does not depend on the acceleration, so the
  fall with it points to a loss of steps or a compliance at high acceleration, and what remains at
  500 mm/s^2 may be backlash. The two are not separated by these data.
- The acceleration of the configuration is that of `tools/config_bench.json` (X 8000, Y 4000
  mm/s^2). The limit of X, 8000 mm/s^2, was confirmed on the machine; that of Y was not read.
- It was decided that this spread passes for the phase: the mechanics of the bench are
  provisional and are taken as the likely source of the deviation. That is not confirmed by these
  data.
- The `M204` limit stays in force until the board restarts or another `M204` is sent.

## Bugs found

- A toolhead reset while the main board still ran an older image took it to `ERROR` (the hello of
  that image carried another build identifier), and it ignored the correct hello that followed. It
  left `ERROR` only after a second reset, with the new main board running. The table of the
  toolhead has no exit from `ERROR` but `ESTOP`. The order of the update is: toolhead, main board,
  then a reset of the toolhead.
- `tools/send_gcode.py` divides by the elapsed time in its last line: a file whose answers come
  within the clock resolution ends with a `ZeroDivisionError` after the lines were sent.

## Architecture changes

None yet.

## Carried forward

- The cause of the deviation of the homing after a file is not separated between loss of steps and
  backlash, and the mechanics of the bench are provisional (#162).
- A glitch in one capture of twelve, cause not known.
- The rate of lines that a sliced file asks for, to compare with the rates above.
- A run of a real sliced file for the host criterion of the exact final position and step count.
- The margin of 4 ms of [ADR 0018](../adr/0018-minimum-block-time.md) with the network and a
  streamed job: the image of this run starts no network (#130, #170).
- `M115` was not sent, so the build identifier printed by the board and the `bench` suffix were not
  read back after the flash.
