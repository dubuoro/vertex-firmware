# CAN link spike (issue #19)

Throwaway bench firmware for both boards. It answers three of the four questions of issue #19:
can the main board (ESP32-S3, on-chip TWAI, ESP-IDF 6.0.1) and the toolhead (BTT EBB42 CAN v1.2,
STM32G0B1, FDCAN2) exchange frames reliably at 1 Mbit/s classic CAN (L1), can they share a time
base (L2, evidence for #33), and what does the toolhead do when frames stop (L4). Question 3
(extruder step delivery) is not in this round; see "What L3 will need".

**Heaters stay physically disconnected and no motor is needed.** The extruder driver pins are
driven to their disabled state and never toggled. No heater, thermistor or fan pin is configured
anywhere: they are not in `docs/architecture/hardware.md`, so they stay in their reset state.

**Flashing needs approval for each run.** Building is always allowed
(`pio run -e <env>`); `pio run -t upload` and a monitor on either board touch the physical
machine and are not done without it.

**Nothing in this directory is a measurement.** The firmware prints counters and the script
prints statistics when the bench has run; the criteria values are the issue's proposals (bracketed
in the issue) and they are not confirmed. Every number the code explains in a comment is
an expectation or a design figure, and the list under "Assumptions the bench has to confirm" is
what stands between this code and a result.

## Environments

One environment per experiment and board. The two boards' environments of an experiment have
matching names and must be flashed as a pair.

| Experiment | Main board (ESP32-S3) | Toolhead (EBB42) |
| ---------- | --------------------- | ---------------- |
| L1 link    | `main_link`           | `toolhead_link`  |
| L2 clock   | `main_clock`          | `toolhead_clock` |
| L4 loss    | `main_loss`           | `toolhead_loss`  |

Build from this directory, in PowerShell:

```text
C:\Users\edubu\.platformio\penv\Scripts\pio.exe run -e main_link
C:\Users\edubu\.platformio\penv\Scripts\pio.exe run -e toolhead_link
```

Image sizes of the toolhead builds, as the build prints them (flash 128 KB, the CB part; RAM as
the board definition declares it, 144 KB; for issue #24):

| Environment      | Flash used | RAM used (static) |
| ---------------- | ---------- | ----------------- |
| `toolhead_link`  | 7,248 B    | 200 B             |
| `toolhead_clock` | 9,184 B    | 296 B             |
| `toolhead_loss`  | 7,196 B    | 216 B             |

These are static sizes; stack is not included. The linker also reports that the ELF has a LOAD
segment with RWX permissions (the vendor linker script); the newlib stubs warn that `_write` and
the like are not implemented, because nothing here uses stdio on the toolhead.

## Layout

| Path                                                             | What                                                                                      |
| ---------------------------------------------------------------- | ----------------------------------------------------------------------------------------- |
| `platformio.ini`                                                 | The six environments                                                                      |
| `CMakeLists.txt`, `targets/CMakeLists.txt`, `sdkconfig.defaults` | ESP-IDF project for the main board                                                        |
| `shared/can_link_wire.hpp`                                       | Wire format: identifiers, payload structs, `static_assert` on sizes                       |
| `shared/can_link_config.hpp`                                     | Run parameters and the issue's criteria values, all named constants                       |
| `shared/link_stats.hpp`                                          | Sequence accounting (lost, gaps, duplicates, out of order, corrupt)                       |
| `shared/sync_estimator.hpp`                                      | Integer offset and rate estimator (toolhead)                                              |
| `targets/esp32s3/`                                               | `can_node` (TWAI), one file per mode: `link_main`, `clock_main`, `loss_main`              |
| `targets/stm32g0/`                                               | `board`, `can_driver` (FDCAN2), one file per mode: `link_tool`, `clock_tool`, `loss_tool` |
| `tools/capture.py`                                               | Record the analyser with `sigrok-cli`                                                     |
| `tools/analyze_clock.py`                                         | Offset and jitter (L2) and stop latency (L4) from a capture                               |
| `tools/pio_flags.py`                                             | C++17 and no-exceptions flags for the toolhead's C++ only                                 |
| `sim/estimator_sim.cpp`                                          | Host simulation of the estimator, see below                                               |

## Wire format

Classic CAN, 11-bit identifiers, at most 8 bytes of payload. Fields are little-endian, which is
how both CPUs lay out a struct, and a `static_assert` on `__BYTE_ORDER__` stops that from
silently becoming false. Every payload struct has a `static_assert` on its size and explicit
underlying types. Identifier order is arbitration priority: SYNC and FOLLOW_UP first, then control,
then the planned streams, then status, and the saturation stream last so the toolhead's frames and
status still win the bus while the main board floods it.

The toolhead has no console pin in `hardware.md`, so it reports through CAN: status frames that
the main board prints on its USB console.

## Bench wiring

All of this is to be checked on the bench; none of it has been connected by this work.

**Main board.** SN65HVD230 transceiver module: TXD (CTX) to GPIO 14, RXD (CRX) to GPIO 21, VCC to
3.3 V, GND to GND. The TWAI controller reads its own bits back, so RX must be connected to the
transceiver (or jumpered to TX); with RX floating the controller sees no acknowledgement and
goes error-passive (#17). Check the module's Rs pin (slope control) is in the state its
documentation says for high speed; this is not in `hardware.md`. GPIO 2 is the marker output to
the analyser. GPIO 8 (`DRIVER_ENABLE`) is driven high first and stays high; it is not wired to
anything needed here. The board's USB port (GPIO 19/20, USB Serial/JTAG) is the console and the
upload path.

**Bus.** CAN_H of the module to CAN_H of the EBB42, CAN_L to CAN_L, twisted pair, as short as the
bench allows. Common ground: the module's GND to the EBB42's GND (the EBB42's transceiver is not
isolated), and the analyser's ground to the same point. Whether the PC's USB ground and the EBB42's
supply ground may be joined is still to be decided.

**Termination.** A classic CAN bus wants 120 ohm at each end, which reads 60 ohm between CAN_H and
CAN_L with everything powered off. Check with a multimeter, power off, both boards connected:
about 60 ohm is both ends terminated; about 120 ohm is one end only; open is none; a few ohm is a
short. Whether the SN65HVD230 module carries a 120 ohm resistor (and whether it is selectable) is
not in `hardware.md`: read the module. Whether the EBB42 has a termination jumper: the schematic
could not be rendered in the session that wrote this, but text extracted from the PDF shows a
jumper `JP1` between the CAN_P and CAN_N nets next to resistor `R23` and the transceiver
(`SN65HVD1050DR`, U7). That is consistent with a termination jumper but is not confirmed;
treat it as unchecked and rely on the multimeter reading.

**EBB42 power.** The extracted schematic text contains the labels "Power&CAN Input",
"Buck,24 0.5A" and "Input,5V 1.5A Output"; what they mean for the bench is not confirmed. Which
supply the bench uses, and whether USB alone powers the CAN transceiver (a 5 V part), is
unchecked. Heaters, fan and the motor stay disconnected either way. The
firmware flashes over USB DFU, so the USB-C cable is needed at flash time in any case.

**Analyser channels** (same file format as the step-generation scripts, one byte per sample):

| Channel | Signal                                              |
| ------- | --------------------------------------------------- |
| D0      | main marker, GPIO 2                                 |
| D1      | toolhead marker / pulse train, PB3 (mirror of PA13) |
| D2      | CAN_TX, GPIO 14                                     |
| D3      | CAN_RX, GPIO 21                                     |
| GND     | common ground                                       |

PA13 is the LED pin and also SWDIO, and no header of the EBB42 reaches it. The firmware therefore
drives the marker on PA13 and mirrors it on PB3 (`board::markerHigh` and `markerLow`); the
analyser takes D1 from PB3. PB3 is not in `hardware.md` and is checked on the schematic before it
is wired. SWD is not available in this spike, so the EBB42 is flashed over USB DFU.

## Flashing

Main board: `pio run -e main_<x> -t upload` over its USB port.

EBB42 over DFU (`upload_protocol = dfu`; needs `dfu-util` and a WinUSB driver for the STM32
bootloader on Windows, neither checked here):

1. Unplug the EBB42's USB-C.
2. Hold the BOOT button (the schematic text names `BOOT` and `RST` buttons; not confirmed on the
   board), plug in USB-C, release, or press RST while holding BOOT.
3. `dfu-util -l` should list an STM32 bootloader device (VID:PID 0483:df11).
4. `pio run -e toolhead_<x> -t upload`, then reset the board (unplug and replug, or RST). The
   `.pio\build\<env>\firmware.bin` is flashed at the start of flash; if the PlatformIO DFU upload
   does not start the program afterwards, a manual `dfu-util -a 0 -s 0x08000000:leave -D
   .pio\build\<env>\firmware.bin` does.

After a reset the toolhead's marker pin shows the SWDIO level (high) until the firmware takes
it; see the assumptions.

## L1 link (question 1, criterion 1)

**What it does.** Both directions at once, sequence-numbered 8-byte frames (the payload is
the sequence number and its bitwise inverse, so corruption shows even without the CAN CRC).
Phase 1 is the planned load, 1,000 frames/s each way (`L1_PLANNED_FRAMES_PER_S`), for 600 s
(`L1_PLANNED_RUN_S`). Phase 2 is saturation from the main board at the lowest-priority
identifier, back to back, for 600 s (`L1_SATURATION_RUN_S`) while the toolhead still sends at
the planned load. Each side counts received frames, sequence gaps (and the number of frames they
skipped), duplicates, out-of-order frames and payloads that fail the inverse check, and reads its
controller's transmit and receive error counters and error state. The toolhead sends its numbers in a
four-frame status set once a second. No gap is smoothed over; the books are also closed against
what each side says it sent, so a frame lost at the very end of a stream shows as `unaccounted`.
Bus-off is recorded with its time on both boards; the recovery is started explicitly after
`L1_BUS_OFF_RECOVERY_DELAY_MS` and announced, never automatic and silent.

**Procedure.** Run time about 21 minutes. Flash `toolhead_link` and `main_link` (after
approval). Power the toolhead, then reset the main board. Open the main board's monitor.
Nothing else is needed; no capture is required. The main board resets the toolhead's counters
over the bus first.

**What the main board prints.**

- A start line with the parameters and thresholds.
- `L1 toolhead reset acknowledged ...` once the toolhead has confirmed zero counters, or
  `L1 waiting for the toolhead's reset status (attempt n/30 ...)` while it has not. If it never
  confirms, `L1 WARNING` says the counters are not comparable.
- One line per second, starting `L1 <phase> <s>/<s> s |`, with the main board's side (frames
  issued, rate, received, lost, gaps, duplicates, out of order, bad payloads, its error counters
  and state, bus-off events and recoveries, queue-full and not-submitted counts, bus errors) and
  the toolhead's side (its issued and received frames, lost, gaps, duplicates, out of order, bad
  payloads, error counters and state, bus-off count, queue-full, receive-FIFO-lost events, and
  `age`, the milliseconds since the toolhead's last status set).
- `BUSOFF ...` lines if either node goes bus-off, with the time, and when the recovery starts.
- After each phase, `draining` lines and a `L1 SUMMARY phase=<name>` block: per direction sent,
  received, lost, gap events, duplicates, out of order, corrupt, and `unaccounted`; the error
  counters at the end; bus-off counts; and one line that compares the lost and bus-off totals with
  criterion 1 as proposed.
- `L1 DONE` after both phases.

**Paste into the issue:** the two `L1 SUMMARY` blocks (each is five lines), plus any `BUSOFF` or
`WARNING` lines and the last per-second line of each phase.

## L2 clock (question 2, criterion 2; evidence for #33)

**Design.**

- Main board local clock: GPTimer 0, 64-bit up counter, clock source XTAL (40 MHz crystal)
  divided to a 1 us tick. A GPTimer rather than `esp_timer` because its alarm interrupt can be
  placed on core 1, and because the same counter is what the SYNC timestamp reads, so the pin and
  the timestamp share one time base. Time zero is the moment the mode starts.
- Two-step sync: the main board sends SYNC (ID 0x001), reads the counter in the transmit-done
  interrupt of that frame, and sends the value in FOLLOW_UP (ID 0x002). Period `L2_SYNC_PERIOD_MS`,
  default 100 ms. For 10 ms or 1 s change `CAN_LINK_SYNC_PERIOD_MS`'s default in
  `shared/can_link_config.hpp` and rebuild `main_clock`.
- Toolhead local clock: TIM2, 32 bit, 1 MHz tick (prescaler 63 on the 64 MHz timer clock),
  wraps every 4295 s, extended to 64 bits in software.
- Toolhead timestamp of the SYNC: the TIM2 counter read as the first thing in the FDCAN receive
  interrupt, not the FDCAN's own timestamp counter. The M_CAN timestamp is taken at the start
  of the frame, while the main board stamps the end of its transmission; the frame length
  varies with bit stuffing, so the start stamp would carry a variation that the receiver cannot
  correct. Added error: interrupt entry latency (16 cycles plus the prologue, a fraction of a
  microsecond at 64 MHz), jitter from a higher-priority TIM2 interrupt in progress, 1 us tick
  quantisation, and a constant that is the difference between the two controllers' "frame done"
  instants. The constant is not estimated by the firmware: it shows as the mean offset on the
  analyser, and `L2_SYNC_BIAS_NS` (zero) removes it once known. The same applies on the main
  board: the transmit-done interrupt's latency, including the core's other work, is on that
  stamp.
- Estimator (`shared/sync_estimator.hpp`, integer only): an alpha-beta filter on offset and rate.
  A prediction `p = offset + skew * dt` and a residual `r = measured - p`; then
  `offset <- p + r/a`, `skew <- skew + (r/dt)/b`, with `a = min(n, 8)` and `b = min(n, 128)` for
  the n-th pair (`L2_ALPHA_DIV`, `L2_BETA_DIV`). A pair more than `L2_OUTLIER_NS` off the
  prediction is dropped and counted once the filter reports locked; `L2_RELOCK_OUTLIERS` (8)
  of them in a row mean the baseline moved, and the estimator starts over (#50). The 8 is not
  measured: no run has recorded how long outliers last on a healthy link, so the first bench run
  should note the longest run. The gains are not tuned; they
  were chosen for a 100 ms period, and at 10 ms the rate term is noisier because `r/dt` has
  a smaller `dt`.
- Markers: both boards raise a pin for `L2_MARKER_PULSE_US` (100 us) at every multiple of 10 ms
  of shared (main board) time. The ESP32-S3 has no event task matrix (no ETM in its `soc` headers),
  so there is no hardware path from the timer to GPIO 2. The main board's GPTimer alarm fires
  `MARKER_LEAD_US` (20 us) before the edge on core 1; the interrupt spins on the counter until it
  reaches the target and writes the GPIO register. What is left is the spin loop's step (one
  counter read), the 1 us counter quantisation, and the register write; an interrupt entered after
  its target is counted (`marker_late`, `marker_max_late_us`). On the toolhead PA13 has no timer
  output function, so a TIM2 compare interrupt (highest priority) writes the pin: entry latency is
  a constant that adds to the offset, its jitter is a few cycles of flash wait state, and the
  compare quantisation is 1 us. The toolhead arms each edge from the current estimate after the
  previous pulse ended, so an edge uses the freshest estimate available at that time.

**Procedure.** Run time at least 12 minutes (600 s for the criterion plus the estimator's
warm-up). Flash `toolhead_clock` and `main_clock`. Wire the analyser (D0, D1, GND at least).
Start the capture, power the toolhead, then reset the main board.

**What each board prints.** The main board prints one line per second, starting `L2 <s> s |`:
SYNCs and FOLLOW_UPs sent, rejected FOLLOW_UPs, failed SYNCs, the last stamp, marker edges and
late edges, its error counters and state, and the toolhead's view from its status frames: pairs
used, pairs dropped (saturates at 255), `locked`, `markers` (started), the estimated rate in ppb
(`skew`, main time minus toolhead time), the estimated offset in us, the last residual in ns, and the
mean absolute residual in ns. The toolhead prints nothing.

**Capture and analysis.**

```text
C:\Users\edubu\AppData\Local\Programs\Python\Python313\python.exe tools\capture.py 700 8000000 clock
C:\Users\edubu\AppData\Local\Programs\Python\Python313\python.exe tools\analyze_clock.py captures\<file>.bin 8000000 --skip-s 30
```

`capture.py` takes the seconds, the sample rate and a name, and writes under `captures/` (not
committed). It uses `sigrok-cli` with the `fx2lafw` driver as the step-generation spike does, and
warns when the wall clock exceeds the samples (data dropped, see #12). 8 MHz gives 0.125 us per
sample and 4.8 GB for 10 minutes; 24 MHz gives 0.04 us but 14 GB. The analyser's own crystal is
not locked to either board, and its error appears as drift.

`analyze_clock.py` pairs each rising edge on D0 with the nearest rising edge on D1 and prints the
offset (D1 minus D0, positive means the toolhead is later): min, mean, max, standard deviation,
peak to peak, drift (linear fit, in us/s and ppm), the offset about its trend, a per-60-s mean
table, and the comparison with criterion 2 as proposed (offset at most 50 us, jitter at most 20
us, 600 s; read from `shared/can_link_config.hpp`). It tells you how many D0 edges had no partner
(toolhead markers missing). Run without a capture it prints its usage and exits with status 1.
Before a capture from the bench exists it has been exercised only on a synthetic file generated for the
test, which says nothing about the hardware.

**Paste into the issue:** the full `analyze_clock.py` output; the main board's `L2` line at the
start, at about 60 s and at the end; and the analyser's sample rate.

## Late marker interrupt (#60)

`main_clock_late` is the clock image with the marker interrupt held 200 us after it is entered,
once every 500 rising edges (one every 5 s), by `CAN_LINK_LATE_ISR_US`. The falling-edge alarm of
that pulse is then behind the counter when it is set, the state the guard of #60 recovers from.
Without the guard the marker stops at the first injection and does not come back.

**Procedure.** Flash `main_clock_late` and `toolhead_clock`, and reset the EBB42. Capture D0 and
D1 at 8 MHz for 120 s (about 1 GB), and read the console of the main board:

```text
C:\Python313\python.exe tools\capture.py 120 8000000 late C:\vertex-captures
C:\Python313\python.exe tools\analyze_clock.py C:\vertex-captures\<file>.bin 8000000 --skip-s 30
```

Expected: `marker_edges` grows at 200 a second to the end of the run; `marker_late` rises by two at
each injection (the delayed rising edge and the falling edge that follows it) and
`marker_max_late_us` is about 180 to 200; the capture has an edge on D0 every 10 ms, with the
injected pulses short (the falling edge fires about 5 us after the late rising one) and an offset
of about -180 us on them against about -4 us elsewhere. A marker that stops after the first
injection shows as `marker_edges` frozen and D0 silent after it.

## L3 step interrupt (question 3, option A, toolhead only)

`toolhead_l3` plays the step segments of the host model (`sim/l3_sim.cpp`, tables in
`targets/stm32g0/l3_tables.hpp`, regenerated with `l3_sim --emit targets/stm32g0/l3_tables.hpp
13000`) at 13,000 steps/s with no CAN, to find what the step interrupt costs on the
Cortex-M0+. **The main board is not needed.** Three tables play forever, each followed by a
pause of 1 s: a constant rate (3 s, 39,000 steps), pressure advance (5.6 s, 55,510 steps) and
a 10% ripple at 50 Hz (2 s, 25,999 steps). The image is 22 KB of flash and 732 bytes of static
RAM.

**Wiring** (analyser ground to the EBB42 ground):

| Channel | Signal                                                           |
| ------- | ---------------------------------------------------------------- |
| D0      | PB4, the STEP mirror (reported free; not in `hardware.md`)       |
| D1      | PB3, high while the step interrupt runs (the same pin as before) |

PD0, the real STEP, is not touched: the driver stays disabled (PD2 high) and no motor is needed.

**Procedure.** Flash `toolhead_l3` over DFU and reset the EBB42; the first table starts about 2 s
after the reset. Start the capture before the reset, at 8 MHz for 25 s (about 200 MB), then read it:

```text
C:\Python313\python.exe tools\capture.py 25 8000000 l3 C:\vertex-captures
C:\Python313\python.exe tools\analyze_l3.py C:\vertex-captures\<file>.bin 8000000
```

For each run it prints the steps against the table, the interval and width of STEP, the duty of
the interrupt (the CPU load of the step path), the width of the interrupt that makes a rise and
of the one that makes a fall, and the distance of each step from the time the table gives after
the linear drift between the two crystals is removed. The script was checked on a synthetic
capture built from the tables, not on the bench.

What the figures include and leave out: two stores per entry for the busy pin; two interrupts
per step (the pulse is made by two compares, a hardware pulse would halve the entries); the
64-bit arithmetic of the model, the interrupt running from flash with its wait states; not the
CAN receive path, the heartbeat or any other task, and PD0 is not written. A late step is moved
just ahead of the counter, so it shows as a short interval on the analyser and is not counted
anywhere on the board.

## L3a steps over CAN (question 3, option A, both boards)

`main_l3a` and `toolhead_l3a` play the tables of the host model (`shared/l3_tables_us.hpp`, 1 us
ticks, regenerated with `l3_sim --emit shared/l3_tables_us.hpp 13000 1000000`) with the main
board as the reference clock. The main board sends SYNC and FOLLOW_UP as in L2, sends each frame
of a table (an anchor or a segment, 8 bytes) 60 ms before the first step it brings into play, and
raises GPIO 2 at the planned time of every 100th step: the stand-in for an XYZ step. The toolhead
places an anchor on its clock with its estimate of the main board's time, plays the segments in
the step interrupt of L3 step 2 and pulses PB4. The skew of the criterion is the distance between
the marker k and step 100 k. Five runs follow, once the toolhead reports a locked estimate (at
least 16 pairs) in a status less than 1.5 s old, 15 s after the main board starts: the constant
rate, pressure advance, ripple, pressure advance with a loss, and pressure advance again after a
RESUME. Each run starts with a RESUME and a heartbeat every 5 ms until its last frame is out. In
the loss run the main board stops sending at 2.0 s, raising GPIO 2 at the transmit-done of its last
frame (the heartbeat) and holding it for 1 s; the toolhead must stop by itself 20 ms after the last
frame of the stream (`L4_TIMEOUT_MS`), throw its queue away and wait for the RESUME, as in L4. The
main board prints a line a second with the frames sent, the markers, and what the toolhead reports
(steps, late, queue depth, dropped frames, stops, resumes, steps discarded).

**Wiring** (analyser ground to both boards' ground):

| Channel | Signal                                                                                     |
| ------- | ------------------------------------------------------------------------------------------ |
| D0      | main board GPIO 2, the reference marker                                                    |
| D1      | EBB42 PB4, the STEP mirror (reported free; not in `hardware.md`)                           |
| D2      | EBB42 PB3, high while the step interrupt runs                                              |
| D3      | EBB42 PB9, high while the FDCAN interrupt runs (reported accessible; not in `hardware.md`) |

CAN between the boards as in L1. PD0 is not touched, the driver stays disabled, no motor.

**Procedure.** Flash `toolhead_l3a` over DFU and `main_l3a`. Start the capture, 90 s at 8 MHz
(about 720 MB, on a disk with room), then reset the main board and the EBB42, and read the capture:

```text
C:\Python313\python.exe tools\capture.py 90 8000000 l3a C:\vertex-captures
C:\Python313\python.exe tools\analyze_l3a.py C:\vertex-captures\<file>.bin 8000000
```

The script pairs the markers with the steps of each run, and reports the offset STEP minus
marker (its mean is the fixed latency of the two edges, its distance from the mean the variable
part, which is what criterion 3 limits), its trend, the CPU duty of the step interrupt and of the
FDCAN interrupt; for the loss run, the steps after the stop marker and the time from the marker to
the last step, which criterion 4 limits to 20 ms. It was
checked on a synthetic capture built from the tables, not on the bench. The frames per second and
the bus load are read from the main board's console, not from the analyser.

What the figures leave out: the SYNC interrupt now competes with the step interrupt (the TIM2
interrupt has the higher priority), which is part of what is measured; the toolhead holds 32
segments at most and the main board's lead is 60 ms, both chosen without a measurement; a late
step is moved ahead of the counter and counted in `late`.

`sim/l3_plan_check.cpp` checks `shared/l3_plan.hpp` on the host (step counts, times, frame
schedule):

```text
g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Ishared sim/l3_plan_check.cpp -o l3_plan_check
```

### L3a with a cable pulled by hand

`main_l3a_pull` is the same main board image with eight runs of pressure advance (about 70 s after
the warm-up), each with its own RESUME, so that a cable can be pulled at any moment of a long
window. The status LED of the EBB42 (PA13) is lit while a run is playing and goes off by itself
when the deadline stops the toolhead: pull a wire with the LED lit for about 2 s, watch it go
off, restore the wire after about 3 s, and repeat in a later run with CAN_L and then with both
wires (at least 10 s after each restore). The
analyser needs the same four channels; D3 (the FDCAN interrupt of the toolhead) is what marks the
last frame the toolhead received. Capture 120 s at 8 MHz (about 960 MB), then:

```text
C:\Python313\python.exe tools\analyze_l3a.py C:\vertex-captures\<file>.bin 8000000 --pull
```

A run cut short with no stop marker is reported as an outage: the time from the last frame
received, the last FDCAN interrupt before the silence, to the last step (criterion 4, 20 ms), the
steps after it, and when the frames came back. The run after it should be complete, with its
skew. The toolhead stays stopped when the cable is restored mid-run, and ignores what the main
board's driver still sends, until the next run's RESUME.

## Hotend loop (issue #21)

`toolhead_hotend` (mode 7, `targets/stm32g0/hotend_tool.cpp`) is the toolhead alone with no CAN, for the cost
of the hotend loop: the heater PHYSICALLY DISCONNECTED and a resistor on PA3. Its code, its pins and its
procedure are in [../hotend-cost](../hotend-cost/README.md). `toolhead_l3a_hotend` is the same loop beside the
step stream of the L3a (`CAN_LINK_HOTEND`): the heater mirror stays on PB3, the step interrupt's busy pin moves to
PB8 and the fault marker is PB9.

## L4 loss (question 4, criterion 4)

**What it does.** The toolhead acts alone: the main board only produces traffic. In this mode
the main board sends a RUN frame every 5 ms (`L4_RUN_PERIOD_MS`) that commands pulses, and the
toolhead plays a steady 500 us train on PA13 as a stand-in for extruder activity (`L4_PULSE_PERIOD_US`,
50 us wide; the real STEP pin, PD0, is untouched). A TIM2 compare deadline, moved by every valid
frame to now plus `L4_TIMEOUT_MS` (20 ms), latches the stop in an interrupt when nothing arrives,
counts it, and discards the pulses still pending. A latched toolhead ignores RUN frames and plays
nothing; only an explicit RESUME frame clears the latch, and it discards whatever was still
pending, so pulses commanded before the loss are never played late. At power-up the toolhead is
latched, so the script's first act is a RESUME.

The main board's script, per cycle: A, RUN frames for 5 s; the last frame commands 100 pulses
(`L4_BATCH_BEFORE_LOSS`), far more than 20 ms can play, so any pulse after the latch would be
stale; GPIO 2 rises in the transmit-done interrupt of that last frame. B, silence for 2 s with the
marker high. C, the marker falls and RUN frames resume for 2 s without a RESUME (the toolhead must
stay stopped). D, RESUME. Repeated `L4_CYCLES` (3) times, then a closing 2 s run so the last
resume is visible, then silence again.

**Procedure.** Run time about 45 s. Flash `toolhead_loss` and `main_loss`. Capture D0 and D1
(D2 and D3 are useful to see the frames). Start the capture, power the toolhead, then reset the
main board. For the cable-pull variant, after a run is going, unplug CAN_H or CAN_L (or both)
between the boards: expect the pulse train to stop within the timeout, the toolhead to stay
stopped with the cable restored and the main board's frames flowing again, and `stops` to rise
by one; only a RESUME sent by the script (or a later reset of the main board in this mode, which
sends one at its start) restarts the train. A single-wire pull may instead produce bus errors and
error-passive or bus-off states before the frames stop; the error counters in the printed lines
show which.

**What the main board prints.** A start line, `L4 cycle n phase X: ...` lines, and one line per
second starting `L4 cycle n/N <phase> <s> s |`: frames sent and rejected, its error counters and
state, and from the toolhead `stops`, `resumes`, `ignored_runs`, `latched`, `pulsing`, pulses
emitted, RUN frames received, `last_stop_gap` (microseconds on the toolhead's timer from the last
valid frame to the latch) and `discarded` pulses. At the end `L4 DONE` with the counts to
expect: `stops` equal to the cycle count plus one for the end of the script, `resumes` equal to
the cycle count plus one. Those are the script's design, not a result.

**Capture and analysis.**

```text
C:\Users\edubu\AppData\Local\Programs\Python\Python313\python.exe tools\capture.py 60 24000000 loss
C:\Users\edubu\AppData\Local\Programs\Python\Python313\python.exe tools\analyze_clock.py captures\<file>.bin 24000000 --mode loss
```

For each D0 rising edge it reports the time to the last pulse on D1 (the stop latency from the
last frame sent, against criterion 4 as proposed: 20 ms), the number of pulses that came after
the stop, and whether the train stayed off during phase C. The proposed limit equals the timeout,
so the result is decided by microseconds; the printed text says so.

**Paste into the issue:** the script's output, and the toolhead counters from the last `L4` line
before and after `L4 DONE`.

## Fatal blink with the watchdog (#49)

`toolhead_link_initfail` is the link image with `can_driver::init` forced to fail (the
`CAN_LINK_FORCE_INIT_FAIL` flag), so `board::fatalBlink` runs with the watchdog already started.
Before the fix of #49 the blink lasted under a second and the IWDG reset the board; after it
the blink kicks the watchdog and goes on.

**Procedure.** Flash `toolhead_link_initfail` over DFU and reset the EBB42. Capture D1 (PB3, the
mirror of the blinking PA13) at 8 MHz for 10 s, then run the check:

```text
C:\Python313\python.exe tools\capture.py 10 8000000 blink C:\vertex-captures
C:\Python313\python.exe tools\analyze_blink.py C:\vertex-captures\<file>.bin 8000000 250
```

Expected: pulses 250 ms wide, 5 s or more without one ending early or a gap. A reset loop shows
as pulses cut short and a different pattern at about 1 s. The main board needs no image of its own;
with `main_link` it prints that it waits for the toolhead and goes bus-off, as in #17.

Control, optional: the same image built from the commit before the fix (`81628c7`) is expected to
show the reset loop, which proves the check can tell the two cases apart.

## sim/estimator_sim.cpp

A host simulation of the L2 estimator against a synthetic clock pair, and a check of the
sequence tracker on a fixed input. **It is a simulation, not a measurement:** the clock rate,
the latencies and the noise are made-up inputs. It checks the arithmetic (no overflow, 64-bit
extension across a 32-bit wrap, convergence of the rate) so that the first bench run is not spent
on an arithmetic mistake. Build and run on any host with a C++17 compiler:

```text
g++ -std=c++17 -Wall -Wextra -Wconversion -DCAN_LINK_MODE=2 -Ishared sim/estimator_sim.cpp -o estimator_sim
estimator_sim [period_ms] [skew_ppm] [noise_us] [seconds]
```

It exits 0 when the sequence tracker's expected counts match. It uses `double` because it is host
code outside the firmware images.

## sim/l3_sim.cpp

A host model of question 3: how extruder steps reach the toolhead. Option A is timestamped
segments of one 8-byte frame each (interval 16.12 fixed point, change of interval per step,
count), replayed by the toolhead in integer arithmetic; option B is rate updates with a periodic
phase reconciliation. The profiles are a constant rate, a trapezoid, a trapezoid with a pressure
advance kick, stop and go, a slow rate and a 10% ripple at 50 Hz, at 6,500, 13,000 and 26,000
steps/s. A is checked by decoding its frames from the fields alone. **It is a model, not a
measurement:** the clock map, interrupt latency, the toolhead's queue and lost frames are not
modelled, the bus load uses the frame time of the L1 saturation run, and the encoder is greedy,
so its frames are an upper bound. Build and run:

```text
g++ -std=c++17 -O2 -Wall -Wextra -Wconversion sim/l3_sim.cpp -o l3_sim
l3_sim [steps_per_s]...
```

It exits 0 when the self-checks hold. It uses `double` because it is host code outside the
firmware images.

## Not in this round: what L3 will need

L3 compares extruder step delivery mechanisms (issue question 3). It needs from L2 the measured
offset and jitter and the sync period that achieves them, from L1 the measured frame rate and
latency under load, and from L4 the stop latency. It also needs a decision on what is delivered
(step times against a shared clock, or a rate), and the real STEP pin (PD0) with the driver
enabled and a motor on the bench. None of that is built here.

## Assumptions the bench has to confirm

Nothing below has been checked on hardware.

1. **System clock and crystal.** The toolhead's PLL set-up assumes the 8 MHz crystal on HSE
   (hardware.md) and reaches 64 MHz: VCO 8 / 1 x 16 = 128 MHz, PLLR / 2 = 64 MHz, flash latency 2.
   The board definition (`btt_ebb42_v1_1`) names the RE part and 64 MHz; the firmware sets the
   clock itself and does not use the definition's. If the crystal is not 8 MHz, the bit rate, the
   timer tick and every number here is wrong, and the toolhead blinks PA13 fast if the oscillator
   does not start.
2. **FDCAN kernel clock.** The bit timing assumes the kernel clock is PCLK1 = 64 MHz (selected
   explicitly in `board.cpp`). Bit timing: prescaler 2, 32 quanta (1 + 26 + 5), sample point
   84.4%, SJW 4. The main board's driver chooses 20 quanta at 80 MHz (prescaler 4) and a sample
   point of 85%, read from the driver's source, not from the registers. Neither is measured on
   the wire; D2/D3 on the analyser can show it.
3. **Alternate function for PB0 and PB1.** AF3 on both, as `GPIO_AF3_FDCAN2` in the STM32G0 HAL's
   `stm32g0xx_hal_gpio_ex.h` (framework-stm32cubeg0). That it is the function routed to those
   pins is from the datasheet's alternate-function table, which is not in the repository. A
   wrong one looks like a dead bus with every voltage correct.
4. **Enable polarity for PD2.** The firmware drives PD2 high as the first thing, assuming it is
   the TMC2209's ENN (active low), so high disables the driver. The schematic has a net named
   `E0_ENN`; the polarity and the external pull direction are not confirmed. If the
   polarity is the other way, the first instruction of the firmware would enable the driver; no
   motor is connected, but verify with the multimeter before powering with a motor attached.
5. **PA13 at reset.** It resets as SWDIO (alternate function, pull-up), so it reads high from
   reset until the firmware takes it; the firmware then drives it low. The analyser will see this.
   Whether the status LED on PA13 lights during that time is not known.
6. **Termination.** Whether the EBB42 has a termination jumper, and whether the SN65HVD230 module
   has a 120 ohm resistor, are unchecked (see "Bench wiring"). The EBB42's transceiver appears
   to be an SN65HVD1050 (5 V part); its supply from USB or the 24 V input is unchecked.
7. **Receive pin on the main board.** The TWAI RX must really reach the transceiver (or be
   jumpered), because the controller reads its own bits back.
8. **ESP32-S3 timers.** The 40 MHz XTAL clock source of the GPTimer and the 1 us divider; that two
   cores reading and the interrupt on core 1 writing the same GPTimer (the read of the counter
   writes an update register) do not disturb each other; that GPTimer alarm values in the past still
   raise the interrupt (the marker's `late` counter should show whether it matters).
9. **Latencies.** The stated interrupt latencies and their jitter (both boards) are design
   estimates, not measurements. The mean offset on the analyser is where the fixed part shows;
   `L2_SYNC_BIAS_NS` is zero until then.
10. **FDCAN interrupt timing.** That the FDCAN new-message interrupt rises at the end of the SYNC
    frame, close enough to the main board's transmit-done interrupt that the difference is a
    constant; that a SYNC and a following frame are not sometimes handled in one interrupt (the
    firmware discards the pair when more than one frame was waiting and counts it as dropped).
11. **Frame counts.** The saturation phase queues two frames at a time from the transmit-done
    interrupt; whether the bus actually stays busy, and the rate it achieves, is read from the
    summary (about 7,100 8-byte frames/s was the figure found for the main board in #17; here
    1 Mbit/s with the toolhead also transmitting is expected to be lower than the theoretical
    bit rate allows, and that is to be measured).
12. **LSI and the watchdog.** The independent watchdog (about 1 s, LSI nominally 32 kHz) is in
    all three toolhead images, kicked from the main loop, and is not behind a flag. The loss
    stop does not depend on it: the latch is made by a timer interrupt. The actual timeout depends on
    the LSI, which is not measured.
13. **DFU.** The BOOT and RST button procedure, the DFU device id and that PlatformIO's `dfu`
    upload reaches the board and starts the program.
14. **Criteria.** The thresholds in `shared/can_link_config.hpp` are the issue's proposals, not
    confirmed. Criterion 4's 20 ms equals the 20 ms timeout, so by construction it
    passes or fails by microseconds.
15. **Console.** The main board's output reaches the host through USB Serial/JTAG at the
    monitor's settings, and prints at one line per second in each mode do not disturb the
    experiments (the transmit paths do not call `printf`).

## Fail-safe (#26, mode 8)

The e-stop frame, the heater link timeout and the outputs of both boards, with the toolhead on the bus.
**The heater is physically disconnected**: PB13 on the toolhead and GPIO 38 on the main board only drive
pins that the analyser reads. DRIVER_ENABLE (GPIO 8) goes low (armed) and high (safe); no motor is needed.
Flashing needs approval for each run (see "Before you flash"). Environments: `main_failsafe` and
`toolhead_failsafe`.

Design decided on 2026-11-21: the e-stop is an event frame with identifier 0x000 (above the SYNC), DLC 2
(reason, source), acted on in the receive interrupt: on the toolhead from RX FIFO 1, ahead of the frames of
FIFO 0. The heater link timeout is 300 ms (`FS_HEATER_LINK_TIMEOUT_MS`), three SYNC periods. The values of
the criteria are in the phase 0 report, "Fail-safe (#26)".

Analyser channels (24 MHz, one capture of 70 s covers two cycles of 30 s):

| Channel | Pin                              | Reads                                                  |
| ------- | -------------------------------- | ------------------------------------------------------ |
| D0      | main GPIO 2, the marker          | the main board's e-stop and the last SYNC before silence |
| D1      | main GPIO 8, DRIVER_ENABLE       | high is safe                                           |
| D2      | main GPIO 38, the bed gate       | low is safe                                            |
| D3      | toolhead PB3, mirror of PB13     | the heater: high is on, low is cut                     |
| D4      | toolhead PB9, the marker         | rises at the toolhead's decision to cut                |

One cycle of 300 SYNCs (30 s), counted by the main board; the toolhead follows it from the SYNC sequence:

| At    | What happens                                                              | Read                                                      |
| ----- | ------------------------------------------------------------------------- | --------------------------------------------------------- |
| 5 s   | the main board raises an e-stop: marker, ENABLE and gate, then the frame  | D0 rises, D1 rises, D2 falls; D3 falls (criterion 3)       |
| 15 s  | silence for 2 s; the last SYNC before it is a 50 us pulse on D0           | D3 falls 300 ms after the pulse (criterion 2)             |
| 25 s  | the toolhead raises its own e-stop, cuts and sends the frame              | D3 falls, D4 rises; D0, D1, D2 follow (criterion 3)        |

A cut is undone by the test after 3 s (the product stays in ESTOP until a reset). The consoles: the main
board prints one line a second with its counters and the toolhead's, which it receives in a status frame
(identifier 0x240).

Not covered by this mode: a hang of a core, the task and interrupt watchdogs of the main board, the
pull-downs at power-up and a brown-out. Those need another image, and there is no switchable supply for the
brown-out.
