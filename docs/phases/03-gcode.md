# Phase 3: G-code and commands

Status: DONE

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
- `M221` and `M900` are ignored by name, as the first sliced file sends them (#172; `fc506a6`).
- A host test runs a file named by `VERTEX_SLICED_FILE` through both boards and writes its step
  counts for `vertex-bench compare`; the test machine has the travel and the limits of
  `tools/config_bench.json` (#172, #173; `fc506a6`).
- The limits of speed and acceleration of each axis are in `bench.toml` of `vertex-bench`, so that
  `analyze` flags the peaks above them (`vertex-bench` `46403a9`).

## Status of the exit criteria

| Criterion                                             | Where | State                                                             |
| ----------------------------------------------------- | ----- | ----------------------------------------------------------------- |
| Every command of the phase has a test, with refusals  | host  | holds (#172)                                                      |
| A real sliced file runs to the end, exact position    | host  | holds: 20,499 lines of a sliced cone, none refused, bench `MATCH` |
| Job limits reach the planner in order, held at cap    | host  | holds (#174)                                                      |
| No line lost with a full queue; `M112`, `M25` at once | host  | holds (#173)                                                      |
| Short segments do not starve the step stream          | host  | holds (`80b578d`); also run on the bench                          |
| The file is sent and ends; homing finds the position  | bench | the file ends; the spread of the homing is accepted for the phase |
| Lines per second over USB, against what a file asks   | bench | measured: the cone asks 25.5 lines/s, 961 lines/s was reached     |

## Measurements

Setup (2026-12-21): both boards on the `-bench` images of `main` at `b2f89e6`, build identifier
`0x2F41521B`; main board `esp32s3-bench`, toolhead `stm32g0-bench` over DFU behind Katapult. The
console is `COM5`. STEP and DIR of X, Y and Z are captured on the analyser (Saleae clone, `fx2lafw`,
8 MHz) with `vertex-bench` `f64bcf1`; channels D0 to D5 as in `bench.toml`. The steps per millimetre
are 80, 80 and 400 (confirmed against the stored configuration), X inverted. Raw recordings and logs
are in `D:\vertex-backups\20261221-bench`.

The runs of the sliced file and of the acceleration (below) were made after the parser fix, on both
boards flashed again from `fc506a6`, build identifier `0xCD1A111A`: any change under `lib/` or
`targets/` changes the identifier, and the toolhead takes the main board's hello only if the two
agree. The toolhead is reset once after the main board is flashed.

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

| File             | Lines | Time    | Rate        |
| ---------------- | ----- | ------- | ----------- |
| `short_segments` | 1201  | 1.2 s   | 961 lines/s |
| `circle`         | 365   | 1.5 s   | 236 lines/s |
| Sliced cone      | 20499 | 802.5 s | 26 lines/s  |

- Measured by `tools/send_gcode.py` from the first write to the last `ok`, with a clock of about
  16 ms resolution. No line was refused, no `!!` was answered and the board did not restart.
- The `ok` of the last line comes when the line is taken, not when the move ends.
- A `G28` is answered at once and the following `M400` returns when the homing ends: 7.5 s.
- The cone is paced by its motion: the file asks 25.5 lines/s on average, and the sender kept that
  rate with no refused line. The two short files end in a second or two and the rate they ask for was
  not computed; the average asked by the cone is the comparison of the criterion. The peak of the
  rate asked locally was not measured.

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

### A sliced file

`Cone_PETG_13m57s.gcode` (OrcaSlicer, Klipper flavour, 23,209 lines, 20,499 of them sent): X 0 to
109.6 mm, Y 0 to 200 mm, Z 0.23 to 68.6 mm, feeds of 10 to 300 mm/s, E and temperatures in the file.
The file is not in the repository. The run uses a copy without its `G28`, which was made before the
capture, because the steps of a homing depend on where the carriage was and the host does not know.
The copy and its reference are in `D:\vertex-backups\20261221-bench`.

| Axis | Forward | Reverse | Net                   |
| ---- | ------- | ------- | --------------------- |
| X    | 437181  | 437181  | 0 mm                  |
| Y    | 447801  | 431801  | 16000 steps, 200.0 mm |
| Z    | 41760   | 14320   | 27440 steps, 68.6 mm  |

- The host run and the capture at the pins agree to the step, on every axis and direction: 1,810,044
  steps in all, difference 0 (`vertex-bench compare`, `MATCH`). The end position is X 0, Y 200,
  Z 68.6, as the host gives. Y 200.0 mm, the end of the travel, is accepted.
- 20,499 lines in 802.5 s, 26 lines/s, no line refused, no restart, no e-stop. The moves ended
  after 803 s, the slicer estimated 837 s.
- Capture intact, 0 violations of the signal contract, 0 glitches.
- Deviation of the commanded path from the nominal one of the file (`vertex-bench analyze`): median
  0.003 mm, p95 0.006 mm, maximum 0.043 mm. It measures the commanded steps, not the position of
  the machine.
- Peak speeds: Y 250.0 mm/s, the limit, for the 300 mm/s feeds of the file; X 183.9 mm/s.
- The first attempt stopped at line 14, `M221 S95`, answered `!! unsupported`: the boards ran the
  image from before the parser fix. Nothing moved after the purge line.

### Acceleration estimate

`vertex-bench analyze` differentiates the steps with a 10 ms filter, and flagged peaks over the
limits in the cone (X 8560, Y 9888, Z 3291 mm/s^2). The same estimator was run on moves of a known
acceleration (`M204` and a long move, back and forth, one axis at a time), with a window of 20 ms (X)
or 40 ms (Y, Z) that fits in the ramp:

| Axis | Commanded | Speed reached | Deceleration measured | Acceleration measured | 10 ms peak |
| ---- | --------- | ------------- | --------------------- | --------------------- | ---------- |
| Y    | 3000      | 250.0 mm/s    | 3005 (100%)           | 3443 (115%)           | 7039       |
| X    | 8000      | 350.0 mm/s    | 8008 (100%)           | 8368 (105%)           | 10538      |
| Z    | 500       | 30.0 mm/s     | 501 (100%)            | 607 (121%)            | 1597       |

- The deceleration equals the commanded value within 0.2%, and the speeds reached are the ones
  asked. The acceleration comes out 5% to 21% higher, which is taken as the edge of the filter at
  the start of a move from rest; that is not confirmed.
- The 10 ms peaks are 2 to 3 times the commanded value in clean moves, so they do not decide a
  violation.
- In the cone, with the 40 ms window, no axis exceeded its limit: the maximum was X 3606, Y 3595,
  Z 447 mm/s^2, against 8000, 4000 and 500; each peak above the limit with the 10 ms filter lasted at
  most 18 ms, at speeds from 1.2 to 9 mm/s. The file asks `ACCEL=3000`, so X and Y are about 120% of
  it, within the bias above. A violation of a few tens of percent cannot be excluded with this
  method.

## Bugs found

- A toolhead reset while the main board still ran an older image took it to `ERROR` (the hello of
  that image carried another build identifier), and it ignored the correct hello that followed. It
  left `ERROR` only after a second reset, with the new main board running. The table of the
  toolhead has no exit from `ERROR` but `ESTOP`. The order of the update is: toolhead, main board,
  then a reset of the toolhead.
- `M221` and `M900` were answered `!! unsupported`, and the sender stopped at the first of them in a
  sliced file. They are ignored by name now (#172; `fc506a6`). `M900 K0.04` had been the example of
  an unsupported word in the parser test, and it is now `M600`.
- The host reader of a test file broke a comment longer than its buffer into two lines, and the
  second looked like a command (`_arc_fitting`). The sender reads whole lines and was not affected.
- `tools/send_gcode.py` divides by the elapsed time in its last line: a file whose answers come
  within the clock resolution ends with a `ZeroDivisionError` after the lines were sent.

## Architecture changes

None. No architecture document describes the command set; it is in the design spec of the phase.

## Carried forward

- The cause of the deviation of the homing after a file is not separated between loss of steps and
  backlash, and the mechanics of the bench are provisional (#162).
- A glitch in one capture of twelve, cause not known (#179).
- The acceleration measured from the steps has a bias of up to about 20% at the start of a move;
  a violation of a few tens of percent is not excluded. The host step stream through the same
  estimator would settle it.
- The sliced file of the host test is not in the repository.
- The margin of 4 ms of [ADR 0018](../adr/0018-minimum-block-time.md) with the network and a
  streamed job: the image of this run starts no network (#176, phase 4; related #170).
- `M115` was not sent, so the build identifier printed by the board and the `bench` suffix were not
  read back after the flash (#180).
- `tools/send_gcode.py` ends with a `ZeroDivisionError` when the elapsed time is zero (#177).
- A toolhead reset while the main board runs another build goes to `ERROR` (#178).
