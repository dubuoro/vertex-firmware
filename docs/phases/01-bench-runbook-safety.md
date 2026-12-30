# Phase 1 bench runbook: the safety checks

The run that closes the bench half of #35, #87, #90, #91 and #93: the gate of flash writes, an `ESTOP`
taken in the receive interrupt, a step stream that runs dry, the fill of the step buffers with the
cache off, and the halt after a failed assertion.

Nothing here was tried. It needs the bench environments of #106, which do not exist yet: the console
of the production images cannot force any of these cases. Each step that flashes, powers or moves the
machine needs approval for that run. Note the commit that is flashed.

## 1. What each check settles

| Check | Issue | Passes when                                                                       |
| ----- | ----- | --------------------------------------------------------------------------------- |
| A     | #87   | The toolhead takes an `ESTOP` in its interrupt, with its task stalled             |
| B     | #87   | An `ESTOP` aborts the step stream from the interrupt, with the state task stalled |
| C     | #90   | A ring that runs dry ends in `ESTOP`, with the drivers disabled on both boards    |
| D     | #35   | A write during a move is refused at the gate and at the ESP-IDF function          |
| E     | #91   | A flash erase with no lock, during a move, does not disturb the step stream       |
| F     | #93   | A failed assertion, in a task and in an interrupt, leaves the board halted        |
| G     | #93   | The same on the toolhead                                                          |

A check that fails is reported with its numbers, and the issue stays open. A check that passes is
written in the thread of its issue; the issue is closed by the commit that records the result.

## 2. What this run cannot show

- **A flash write by ESP-IDF itself.** Nothing starts the network or NVS in phase 1, so the audit of
  what ESP-IDF writes (#35) stays open until the network is up. Check D covers the wrapped functions
  and the gate only.
- **The state of the driver pins during a reset.** Check F reads the pins of a board that does not
  reset. The 0.95 s with `DRIVER_ENABLE` low at a reset is the figure of #26 and is not measured here.
- **The extruder driver.** PD2 reaches no header (skeleton runbook §1).
- **The interrupt of the toolhead on a real stop.** Check A reads the pin of its status LED, which
  the bench image also writes from the interrupt; it shows that the interrupt ran, not what the
  production image does when nothing is stalled.
- **A bus-off** (#51).

## 3. Before any power

The conditions of [01-bench-runbook](01-bench-runbook.md) apply unchanged: sections 2 (safety, with
the heaters disconnected, one loose motor on X and the supply switch in reach) and 3 (wiring), and
the backups of its section 5, which are taken again into a folder of their own. Added here:

- The skeleton run has passed on the same commit: boot to `IDLE`, a long move there and back, `M112`
  and `M999`.
- Analyser D7 on PB3 of the toolhead (SCL of the I2C header), for checks A and G. The status LED
  (PA13) reaches no header, and the toolhead bench image repeats it on PB3. Nothing else is on the
  I2C header.
- The bench images are not the production ones. They are the two `-bench` environments of #106, and
  the production images are flashed back at the end (section 12).
- A bench image has a build identifier of its own, and the boot line of the main board ends in
  `bench`. Both boards carry bench images: a mixed pair ends in `ERROR` at the handshake.
- Section 7 of the skeleton runbook gives the flashing, with `pio run -e esp32s3-bench -t upload`
  and the toolhead image of `stm32g0-bench` written as its section 6 does.
- The `coredump` partition (`0x14000`, 64 KB) is the scratch of checks D and E. The core dump to flash
  is disabled, so it holds nothing; the backup of the board holds it all the same.

## 4. The bench commands

A line that starts with `!` is taken by the bench console and never reaches `MainBoard`. The commands
are the list of #106.

| Command          | Does                                                                      |
| ---------------- | ------------------------------------------------------------------------- |
| `!assert task`   | A failed assertion in the state task                                      |
| `!assert isr`    | A failed assertion in a timer interrupt, 1 ms later                       |
| `!dry <ms>`      | Interrupts masked on core 1 for that long, where the step fill runs       |
| `!erase gate`    | Erases the sector `0x14000` through `FlashGate`                           |
| `!erase wrapped` | The same, through `esp_flash_erase_region`, which the link wraps          |
| `!erase raw`     | The same, through the real function, with no lock: a bypass on purpose    |
| `!estop-rx <ms>` | An `ESTOP` frame into the receive interrupt, then the state task stalled  |
| `!th assert`     | Bench frame 0x3F0: a failed assertion on the toolhead                     |
| `!th stall <ms>` | Bench frame 0x3F0: the state task of the toolhead stalled, at most 800 ms |
| `!th rx`         | Bench frame 0x3F0, the answer on 0x3F1: frames the toolhead ring refused  |
| `!counters`      | Refused flash writes, and the reason of the latch (0 not tripped)         |
| `!steps`         | Net STEP pulses, made and on the pins; not across a homing or stop        |

Each prints `ok` when it has done what it does, or the status that refused it.

`!th rx` prints `th rx dropped <n>`, the count since the boot of the toolhead, or `th rx no reply` after 30 ms (#110).

The bench image of the main board sets the TWAI loopback, so every frame that the board sends comes
back to its own receive interrupt. `!estop-rx` relies on it. The bench images are built by CI as
`esp32s3-bench` and `stm32g0-bench`.

## 5. Capture

Every check starts a capture before the first command, with the tool of the skeleton runbook §9:

```powershell
C:\Python313\python.exe spikes\step-generation\tools\capture.py 40 4000000 <name>
```

Channels as in section 3 of the skeleton runbook, plus D7. Each check below names the edges it reads.
A move is `G1 X40 F600` (about 4 s a turn, 3,200 steps each way) unless it says otherwise.

## 6. Check A: the toolhead takes an `ESTOP` in its interrupt (#87)

Both boards in `IDLE`, a move of `G1 X200 F600` under way.

1. Paste both lines at once, so that they reach the console in one write; typed one after the other,
   `M112` comes after the stall is over:

   ```text
   !th stall 800
   M112
   ```

`!th stall 800` stalls the state task of the toolhead for 800 ms; its watchdog is 1 s.

| Check                          | Expected                                                       |
| ------------------------------ | -------------------------------------------------------------- |
| LED pin (D7), from the D6 edge | Rises within 2 ms, long before the 800 ms of the stall is over |
| `DRIVER_ENABLE` (D6)           | Rises at the same moment                                       |
| Toolhead after the stall       | LED stays lit; no blink of `INIT`                              |

The control, with no stall: the same `M112` lights the LED within the 1 ms of a pass. The two runs
differ by the interrupt only if the first is not late.

## 7. Check B: the main board aborts the stream from its interrupt (#87)

A move of `G1 X200 F600` under way, 5 s in.

1. `!estop-rx 50`: an `ESTOP` frame goes into the receive interrupt of the node, and the state task
   stalls for 50 ms.

| Check                       | Expected                                                           |
| --------------------------- | ------------------------------------------------------------------ |
| STEP_X (D0), from the frame | The last edge within 100 us                                        |
| `DRIVER_ENABLE` (D6)        | Rises after the stall, about 50 ms after the last STEP edge        |
| Console                     | `ESTOP`, with the reason `Remote`                                  |
| `!counters`                 | `latch 2`: the reason `Remote`, which only a received `ESTOP` sets |
| Toolhead                    | LED lit: it received the same frame                                |

The 100 us is the criterion of the step spike for the stop of the pads (phase 0 report, experiment 4).
If the last edge comes after the stall instead, the abort is not in the interrupt: report it.

## 8. Check C: a ring that runs dry (#90)

The ring holds 32.8 ms and ran dry in 31.2 ms in the spike (experiment 4, part A). Two runs, each
from a boot, during `G1 X200 F600`:

| Run     | Command   | Expected                                                              |
| ------- | --------- | --------------------------------------------------------------------- |
| Control | `!dry 15` | `ok`; no stop; the move ends in `IDLE`; the edge count is the command |
| Dry     | `!dry 60` | `ESTOP`, with the reason `StepStream`; the move does not finish       |

In the dry run:

| Check                | Expected                                                      |
| -------------------- | ------------------------------------------------------------- |
| STEP_X (D0)          | No edge after the stall begins plus 31 ms; the line rests low |
| `DRIVER_ENABLE` (D6) | High within one pass after the stream stopped, and stays high |
| Console              | `ESTOP`; the position of the move is not advanced             |
| Toolhead             | LED lit                                                       |

Then `G1 X10 F600`: `!! rejected`, no edge.

## 9. Check D: the gate refuses a write during a move (#35)

A move of `G1 X200 F600` under way. In this order, one at a time, each from a boot:

| Command          | Expected                                                 |
| ---------------- | -------------------------------------------------------- |
| `!erase gate`    | `!! rejected`; `!counters` shows no flash write refused  |
| `!erase gate`    | After the move, in `IDLE`: `ok`                          |
| `!erase wrapped` | The board stops as in check F: `!! assert <id> line <n>` |

`!erase wrapped` reaches `VERTEX_ASSERT(false)` in the wrapper (ADR 0014), and the bench image has
assertions compiled in. The board halts and the move is aborted. The evidence of the refusal is the
line of that assertion, the one of `VERTEX_ASSERT(false)` in `FlashWrap.cpp`; the count of refused
writes cannot be read from a halted board. The move is not disturbed by the write that the gate
refuses.

## 10. Check E: a flash erase with no lock does not disturb the fill (#91)

Experiment 6 of the step spike, once, with the fill in the interrupt of this firmware. A move of
`G1 X200 F600` under way.

1. `!erase raw`: 256 bytes are written to the sector `0x14000` and it is erased, with no lock. The
   write is needed: a blank sector was erased in under 0.4 ms, too short to test anything.

| Check       | Expected                                                                                    |
| ----------- | ------------------------------------------------------------------------------------------- |
| Console     | `erase <us> us, fills <n>, gap <us> us`, then `ok`; no reset, no `last assert` at next boot |
| Erase       | Over 20,000 us: a whole erase                                                               |
| Gap         | 512 us, the period of a buffer: the fill interrupt was never held back                      |
| STEP_X (D0) | The edge count of the move; at cruise no interval over 1.5 ms                               |
| State       | `IDLE` at the end of the move                                                               |

At cruise the interval between steps is 1.25 ms (800 steps/s). The edges alone do not show an
interrupt held back for less than the 32.8 ms of the ring.

A reset here means that the interrupt reached something in flash with the cache off: the table of the
filler before #91, or another read that `check_iram` does not see. Report the reset reason and the
time from the command.

**The control, which must fail** (#38): the same, with `VERTEX_RAM_CODE` removed from the three
declarations of `motion::AxisMove`, a build that is not committed. `check_iram` reports it and the
board resets at the erase. The toolhead takes the image of the same tree, or the handshake fails.

## 11. Checks F and G: the halt after a failed assertion (#93)

### F: the main board

Each from a boot of both boards, 60 s capture, a move of `G1 X200 F600` under way 5 s in. The
reset button of the toolhead is pressed before each run: only that leaves the `ESTOP` of the run
before, and its LED stays lit until then.

| Run | Command        |
| --- | -------------- |
| 1   | `!assert task` |
| 2   | `!assert isr`  |

| Check                | Expected                                                               |
| -------------------- | ---------------------------------------------------------------------- |
| Console              | A line `!! assert <id> line <n>`, and nothing after it                 |
| STEP_X (D0)          | No edge after the assertion                                            |
| `DRIVER_ENABLE` (D6) | High from the assertion to the end of the capture; **no low interval** |
| Time                 | The board still halted at 30 s: more than the 5 s of the task watchdog |
| Toolhead             | LED lit: it received the `ESTOP` of the halt notifier (link §4)        |

Then the reset button: the boot prints `last assert <id> line <n>` with the same values.

**A low interval on `DRIVER_ENABLE` of about a second is a reset**: the halt did not hold. Stop,
cut the motor supply and report which watchdog it was (the reset reason is on the console).

### G: the toolhead

`!th assert`, the status LED on D7, the capture 60 s.

| Check | Expected                                                        |
| ----- | --------------------------------------------------------------- |
| LED   | Lit at once and lit to the end of the capture; no blink at 1 Hz |
| Time  | Still halted at 30 s: more than the 1 s of the watchdog         |

Then reset the toolhead: the LED blinks in `INIT` and the main board's `M999` is not needed.

## 12. After the run

- Power off both boards.
- Flash the production images back, by the steps of the skeleton runbook, or restore from the folder of
  section 3.
- After flashing the production images, the boot line of the main board has no `bench` and the board
  reaches `IDLE`.
- Write in each issue its result: the commit, the build identifier, the check, the numbers read and
  what was not run. A check that was not run is said so.
- Add the measurements to [01-foundations](01-foundations.md). The decisions that the result changes go
  to the architecture documents, in the present tense, and the reasoning to an ADR.
