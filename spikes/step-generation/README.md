# Step-generation spike (issue #12)

Throwaway. The questions, candidates, pass criteria and safety rules are in the issue; results go
in the phase 0 report. One PlatformIO environment per experiment, outside `tools/check_all.py`.

## Experiment 1: LCD_CAM i80 bring-up (`pio run -e exp1`)

Prints over the board's USB console. Needs approval to flash.

- Lanes: STEP X/Y/Z on GPIO 15/6/4, DIR X/Y/Z on 16/7/5 (`docs/architecture/hardware.md` 1.1).
  GPIO 8 (DRIVER_ENABLE) is held high, so the drivers stay disabled. GPIO 2 is the marker.
- Analyser: STEP and DIR of each axis, GPIO 8, GPIO 2 (channel map below). Start the capture when the board prints
  "capture starts in 10 s".
- Rate sweep (10, 5, 4, 2.5, 2, 1 MHz and 500 kHz): 32,736 ticks per rate with one pulse per axis
  period (X 100 us, Y 200 us, Z 400 us). Prints the divider pair, the measured rate, the quantised
  pulse width against 2 us, and expected against PCNT counts. The marker is high during each rate.
- Idle cases 1 to 8 at 1 MHz: stream ends or starves, last byte STEP low or high, output-always-on
  on or off. The marker pulses N times at the start of case N. Prints the pad levels at +20 ms,
  +320 ms, after stopping, and +620 ms.

### Capture and analysis

Analyser channels: D0 STEP_X, D1 DIR_X, D2 STEP_Y, D3 DIR_Y, D4 STEP_Z, D5 DIR_Z, D6 DRIVER_ENABLE
(GPIO 8), D7 marker (GPIO 2), plus ground. `sigrok-cli` with the `fx2lafw` driver; raw captures go
to `captures/` (ignored).

```text
python tools/capture.py 40 24000000      # start it, then reset the board
python tools/analyze_exp1.py captures/<file>.bin
```

## Experiment 4: fail-safe (`pio run -e exp4`)

Three axes at a 2 MHz step clock, ring 64 x 1 KB, integer fill in the cache-safe GDMA interrupt
on core 1, no network and no CAN. GPIO 8 is driven high first and stays high, and the only pins
configured are the ones listed for experiment 1 (STEP/DIR 15/16, 6/7, 4/5, GPIO 8, marker GPIO 2).
The idle watchdog setting is the one already in `sdkconfig.defaults`; nothing else is disabled.
Needs approval to flash. Wiring and analyser channels are those of experiment 1; no
jumper is needed. Start the capture when the board prints "capture starts in 10 s".

What the run does (the console prints one block per repetition, then a summary):

- Part A, underrun: at 40,000 steps/s per axis the fill interrupt stops refilling at a
  pseudo-random buffer (fixed seed) and the marker rises at that moment. 12 repetitions with the
  last committed byte STEP low (group 1) and 12 with it STEP high (group 2). Printed per
  repetition: how many buffers were committed ahead of the read point, whether and when the
  descriptor error fired, the pad levels at +20 ms and +170 ms, PCNT against the number of steps
  handed to the ring (counted from the ring bytes), and whether the EOF count, PCNT or pads change
  after the stream ran out (a replay). Then a restart with the other DIR pattern, checked by PCNT
  against the commanded count.
- Part B, e-stop: groups 3 to 18, 25 repetitions each: abort from a task on core 0 (inside a
  critical section) and from a GPTimer interrupt on core 0, at 40,000 and 80,000 steps/s, each
  with four stop orders (`force-first`, `lcd-first`, `dma-first`, `lcd-reset`, see `abortNow`
  in the source). The marker rises first in the aborting code. The stop is: STEP pads forced low
  through the GPIO matrix (the pad switched from the LCD_CAM signal to the plain GPIO output
  register, which is low), `lcd_ll_stop` and `gdma_stop`. The printed request-to-return time is
  measured with the CPU cycle counter on the same core. The STEP pads read through `GPIO_IN`
  just before the force are printed; a pad found high is a pulse cut short.
- Part C, position recovery (evidence for issue #32): after each abort the code reads the GDMA
  current descriptor, the prefetched one and the GDMA FIFO fill counts, and counts the STEP
  rising edges in the ring below the byte the pins are taken to have reached. The model assumes a
  constant lag D (bytes) between "read by the DMA" and "on the pins". D is fitted to the first
  half of each group from PCNT, which is the hardware truth, and applied to the second half, so the
  printed difference of the held-out repetitions is the honest figure. Two models are tried:
  A uses the descriptor alone, B also subtracts the GDMA FIFO count. If no constant fits, the
  output says so and gives the interval, which is the bound on the position error. Descriptors
  are 64 B (32 us) so the position resolves to a fraction of a step at 40,000 steps/s; the ring
  holds back the newest two consumed buffers from refill so the bytes still in the FIFOs can be
  read back (2 of 64 buffers of lookahead).
- After every abort and underrun the stream restarts from scratch (LCD_CAM reset, new ring, new
  DIR pattern, first STEP 4 us after the first byte, marker high 1 ms) and PCNT is checked against
  the commanded 50 ms move.

Assumptions the run confirms or refutes (they are listed in the source header): that
`lcd_ll_stop` halts the lanes and the pads stay low after the forced level; that the forced
level is immediate (analyser: no STEP edge after it); that the GDMA descriptor register names
the descriptor being read; that the FIFO lag is constant. The PCNT comparison in part C is the
check of the last two.

Marker conventions for the analyser: bursts of N pulses of 20 us are the group id, a 3 ms high
pulse is an abort or underrun, a 1 ms high pulse is a restart.

Duration: about 17 s for part A, about 3 minutes for part B (estimate from the delays in the
code, not measured), so record about 5 minutes. 12 MHz sampling is enough (the 2 us pulse is 24
samples) and keeps the file near 4 GB; capture.py takes the rate as its second argument.

```text
python tools/capture.py 330 12000000 exp4   # start it, then reset the board
python tools/analyze_exp4.py captures/<file>.bin 12e6
```

The analyser prints per event the time from the marker to the last STEP edge of each axis, any
edge after the stream went quiet (gap over 500 us, `--quiet-us`), the width of the last pulse
and the level the pad rests at, and per restart the DIR setup and hold and the edge count of the
restarted move. The summary judges criterion 4 (last STEP edge within 100 us of the marker, part
B) and criterion 5 (DIR at least 2 us before the next STEP and 2 us after the previous one).
Paste into the issue: the summary lines of the console and of the analyser, the part C
distribution lines, and the output of a few repetitions from groups 1, 2, 3 and 15.

## Experiment 6: flash writes during motion (`exp6_*` environments)

Non-negotiable 2 forbids internal flash writes while the machine moves. This experiment measures
what a write costs so the rule rests on a number; it does not change the rule. Three axes at
40,000 steps/s (one phase at 80,000), 2 MHz, ring 64 x 1 KB. No WiFi and no credentials. GPIO 8
high first and for the whole run; the pins are those of experiment 1 plus GPIO 14 and 21 in the CAN
environments. The idle watchdog setting is that of `sdkconfig.defaults`; nothing else is disabled.
Needs approval to flash.

Phases of 20 s (`EXP6_PHASE_S`), each started by a burst of phase number + 1 marker pulses, and the
marker is high for the duration of every flash operation:

| Phase | Load                                                              |
| ----- | ----------------------------------------------------------------- |
| 0     | baseline, no flash activity                                       |
| 1     | NVS: 1500 B blob set and commit in a loop                         |
| 2     | raw 4 KB sector erase, 256 B write and 3840 B write on `scratch`  |
| 3     | raw 64 KB erase (block-erase command if the API takes it), same writes |
| 4     | as phase 2 at 80,000 steps/s                                      |

Raw operations touch only the 256 KB `scratch` data partition of `partitions_exp6.csv` (subtype
0x99, 64 KB aligned); NVS and the app are never erased directly. Per phase the console prints the
lookahead floor (overall and while a flash operation ran), the longest gap between end-of-frame
interrupts, fill maximum and mean, descriptor errors, late pulses, PCNT against commanded per
axis, the min/mean/max duration of each flash operation, a core-1 1 ms ticker (the length of the
window in which tasks on core 1 did not run) and, with CAN, frames, failures, bus-off events, bus
errors and the longest gap between transmit-done callbacks. In the task variant it also prints the
longest wait from the interrupt to the start of the refill, which is the number to compare with
the 32.8 ms of lookahead.

| Environment       | Fill                     | CAN chain | sdkconfig files added to `sdkconfig.defaults`        |
| ----------------- | ------------------------ | --------- | ----------------------------------------------------- |
| `exp6_isr`        | interrupt, integer       | no        | `exp6.defaults`                                       |
| `exp6_task`       | task on core 1, float    | no        | `exp6.defaults`, `exp6_rtos_iram.defaults`            |
| `exp6_isr_can_plain` | interrupt, integer    | yes, TWAI as it is by default (control) | `exp6.defaults`         |
| `exp6_isr_can`    | interrupt, integer       | yes, IRAM-safe TWAI | `exp6.defaults`, `exp6_rtos_iram.defaults`, `exp6_twai_iram.defaults` |
| `exp6_task_can`   | task on core 1, float    | yes, IRAM-safe TWAI | as the previous one                                    |

How the sdkconfig differs per environment: each `exp6_*` environment passes
`-DSDKCONFIG_DEFAULTS="sdkconfig.defaults;exp6.defaults;..."` through `board_build.cmake_extra_args`
and `board_build.partitions = partitions_exp6.csv`. Environments `exp1` to `exp4` do not pass them,
so their generated `sdkconfig.<env>` is unchanged. A generated `sdkconfig.<env>` keeps the old
values: delete it after editing a defaults file. `exp6_rtos_iram.defaults` sets
`CONFIG_FREERTOS_IN_IRAM` (the task variant wakes the filler from the interrupt, and IDF 6.0.1 keeps
those FreeRTOS functions in flash by default); `exp6_twai_iram.defaults` sets
`CONFIG_TWAI_ISR_CACHE_SAFE` (which selects the ISR in IRAM and the object in cache-safe memory)
and `CONFIG_TWAI_IO_FUNC_IN_IRAM` (`twai_node_transmit`, called from the transmit-done callback).
The first lines of the console print which of these were in effect.

CAN environments: the TX-to-RX jumper between GPIO 14 and GPIO 21 is needed, as in experiment 3;
self-test and loopback are enabled and frames are chained from the transmit-done callback. No
transceiver is needed. In `exp6_isr_can_plain` the frame chain is expected to stop during flash
writes, as in the experiment 3 NVS run; the other CAN environments test whether the IRAM-safe options
prevent that. Both are statements to be checked against the printed gap, not results.

Assumptions the run confirms or refutes (listed in the source header): that the 64 KB range uses a
block erase (its duration is several times the sector erase), that a flash operation stops tasks on
core 1 but not the cache-safe interrupt, and that `CONFIG_FREERTOS_IN_IRAM` is enough for the task
variant. If the task environments panic with "Cache disabled but cached memory region accessed",
something else on the wake-up path is still in flash and that is the finding.

Duration: five phases of 20 s plus about 3 s each and the 10 s start delay, about 2 minutes, so
record 140 s at 12 MHz.

```text
pio run -e exp6_isr                            # likewise exp6_task, exp6_isr_can_plain, exp6_isr_can, exp6_task_can
python tools/capture.py 140 12000000 exp6_isr  # start it, then reset the board
python tools/analyze_exp6.py captures/<file>.bin 12e6
```

The analyser finds the phases as the runs of STEP activity, counts rising edges per axis against
the commanded count, and reports the gaps between consecutive STEP edges separately for gaps that
overlap a marker-high window and for the others. Paste into the issue, for each environment: the
per-phase console blocks and the analyser output.

## Homing window (`exp3_window`, #32)

The fill commits only `window` buffers ahead of the DMA instead of the whole ring of 64, under the
network and PSRAM load of experiment 3 (`tools/load_pc.py`, 175 s, no CAN load). Three axes at
40,000 steps/s, the largest fill. Run on 2026-11-21; the console log is in
`captures/exp3_window_console.txt`, which is not tracked.

| Window (ms)  | Run   | Lookahead floor | Interrupt gap (nominal 512 us) | Fill interrupt max | PCNT against the command |
| ------------ | ----- | --------------- | ------------------------------ | ------------------ | ------------------------ |
| 8 (4.10)     | 30 s  | 7 of 8          | 473.5 to 550.4 us              | 66.4 us            | equal on 3 axes          |
| 4 (2.05)     | 30 s  | 3 of 4          | 483.2 to 540.8 us              | 66.6 us            | equal on 3 axes          |
| 3 (1.54)     | 30 s  | 2 of 3          | 480.2 to 543.7 us              | 66.7 us            | equal on 3 axes          |
| 2 (1.02)     | 0.1 s | 1 of 2          | not meaningful                 | 15.6 us            | 0: descriptor error after 2 buffers |
| 1 (0.51)     | 0 s   | not meaningful  | not meaningful                 | 0                  | 0: descriptor error at the start    |

- Windows of 8, 4 and 3 buffers: no descriptor error, no late pulse, the PCNT equal to the command
  on every axis, and the floor is the window minus one, as with the whole ring (63 of 64).
- A window of 2 stopped with a descriptor error after two buffers, 0.1 s into the run, with the
  load running. A window of 1 stopped at the start. Not diagnosed: the failure comes at the start of
  the run and not after a long time, so it is not a refill that the load made late. That the DMA
  needs the descriptor after the one it plays to be owned already is a hypothesis.
- Windows are of 30 s each, not a soak, with the synthetic load of experiment 3 on a station
  connection. Not covered: a window under the load of a real client, a longer run, AP mode.
- The underrun itself (a descriptor error stops the stream and nothing is replayed) is the result
  of part A of experiment 4.

## Fail-safe: the hang (`exp3_hang`, #26)

What STEP, DRIVER_ENABLE and the bed gate do when a core hangs, until the watchdog resets the board.
**The bed heater is physically disconnected**: GPIO 38 only drives a pin that the analyser reads. No motor is
needed. Flashing needs approval for each run. The build is the default optimisation (-Og), the task watchdog
watches the idle task of both cores with panic (`exp3_hang.defaults`), 5 s, and the interrupt watchdog is the
default, 300 ms on both cores (`sdkconfig.exp3_hang`).

One stream of 60 s at 40,000 steps/s on three axes, no network load. The board waits for `/go`:

```none
Invoke-WebRequest "http://<board ip>/go?hang=N&at=MS&gate=G&wdt=MS"
```

| Option | Values                                                                                              |
| ------ | --------------------------------------------------------------------------------------------------- |
| `hang` | 0 none; 1 core 1 interrupts off (the fill stops); 2 core 1 task in a loop; 3 core 0 interrupts off; 4 core 0 task in a loop; 5 `esp_restart()`; 6 `abort()` |
| `at`   | ms after the stream starts (default 3000)                                                           |
| `gate` | 0 not driven; 1 GPIO held high by the CPU; 2 LEDC at 20 Hz, 50% (hardware PWM, runs without the CPU) |
| `wdt`  | the task watchdog timeout in ms, 0 keeps 5 s                                                        |

Analyser channels (24 MHz): GPIO 15 (STEP X), GPIO 2 (the marker: high from the start of the stream, falls at
the hang), GPIO 8 (DRIVER_ENABLE: low is armed, high is safe) and GPIO 38 (the gate). Capture about 12 s from
before `/go`; after a reset the board waits for `/go` again.

Readings of each run: from the marker falling to the last STEP edge; to DRIVER_ENABLE rising; to the gate
falling or stopping; to the reset (the board restarts and the pins are released). The runs, each with
`gate=1` and `gate=2` where the gate matters:

1. `hang=1`: the fill stops, so the ring runs dry (about 32 ms); the interrupt watchdog should reset at 300 ms.
2. `hang=2`: the fill interrupt goes on, so STEP keeps running until the task watchdog resets at 5 s.
3. `hang=3` and `hang=4`: the same on core 0.
4. `hang=2` and `hang=4` with `wdt=1000`, to see the effect of the timeout.
5. `hang=5` and `hang=6`: the pins across a software reset and a panic.
6. `hang=0`: the baseline, the stream to its end.

Not covered: the pull-downs at power-up and a brown-out (no switchable supply), and STEP and DIR of a real
planner that stops feeding the fill.
