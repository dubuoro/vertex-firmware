# Phase 0: Spikes

Status: DONE (2026-11-22)
Verdict: build system PASS (ADR 0001); step generation PASS, mechanism A adopted (ADR 0002)
Hotend control cost (#21): float 0.11% of the core and integers 87 times less, jitter 0.23% over ten minutes beside the extruder's stream, cut-off bound about 10.1 ms; the three criteria met
CAN link (#19): link, clock and loss within the proposed limits; extruder step delivery: option A adopted (ADR 0006), measured on the bench over CAN with its stop on loss, also by a pulled cable; option B modelled on the host only
Fail-safe (#26): the e-stop across the link (0.14 ms and 0.08 ms) and the heater cut on silence (300.1 ms) meet their criteria; after a hang of the main board DRIVER_ENABLE is safe only 0.95 s after the reset, and a hardware PWM on the gate survives it; the watchdog timeout is not decided
Moonraker subset (#27): Mainsail connects to the API on the board with three axes stepping and the step stream stays exact (PCNT equal over 900 s, floor 63 of 64); up to 6 websockets cost 3.2 KB of steady RAM and no leak was seen; the files of Mainsail are served from a 4 MB flash partition (3.1 MB packed) at 4.5 to 5.6 s for the 193 files, also with the stream, which stays exact (ADR 0011, accepted)
Toolhead update path (#24): Katapult (3,772 bytes, application at 0x08002000) updates the toolhead from the main board over CAN, 7,572 bytes in about 0.43 s with 0 differences on read back; an interrupted transfer leaves a toolhead that does not run until a double reset as built, but not when the host writes a launch stub last (2 of 2 power cuts stayed in the bootloader); Katapult with that order is adopted (ADR 0010, accepted), and a host that stops in the middle of a command wedges it until its power is cut
Closed on 2026-11-22: every spike of the exit criteria has a verdict above, and the decisions they led to are ADRs 0001 to 0012 (0007 and 0008 are proposed and are accepted at the start of phase 2, when the real planner, generator and print path can be measured). What was left open is in "Carried forward" and in the issues of the phases that pick it up.

## Scope

Retire the largest risks with measured, throwaway experiments, each with its question and pass
criteria fixed in an issue before measuring. Measured so far, in the sections below: the
build-system layout (#2), step generation on the ESP32-S3 (#12), CAN on the main board (#17),
the TWAI to EBB42 link (#19, questions 1, 2 and 4), the motion architecture (#20, in part), the
resource budget (#22), the SD feed under motion (#23), the flash layout and OTA (#25) and the
hotend control cost on the STM32G0 (#21), fail-safe and e-stop across both boards (#26, in part) and the
toolhead footprint and CAN update path (#24, in part) and the Moonraker-compatible subset (#27). Every spike
has now been measured at least in part.

## Built

- `spikes/build-system/`: six layers (`core`, `hal`, `thermal`, `motion`, `toolhead`, `app`) as
  one PlatformIO library each under `lib/`, a target per image under `targets/`, built for
  `native`, `esp32s3` (ESP-IDF) and `stm32g0` (stm32cube), and a Unity test.
- `spikes/step-generation/` (#12): LCD_CAM i80 fed by GDMA from a circular ring of bytes, one
  byte per step-clock tick with STEP and DIR as bit lanes. One environment per experiment
  (`exp1`, `exp2`, `exp3`), the capture and analysis scripts under `tools/`, and the network
  load generator for the PC (`load_pc.py`). Code in #15, #16 and #18.

## Measurements

Windows 11, PlatformIO Core 6.1.19, `espressif32@7.0.1` (ESP-IDF 6.0.1, GCC 15.2),
`ststm32@19.7.0` (STM32Cube G0 1.6.2, GCC 7.2.1), `native` (GCC 15.2). Source: the spike,
commands in its README.

| Build                                                          | Result | Time   |
| -------------------------------------------------------------- | ------ | ------ |
| `native`, clean                                                | exit 0 | 1.5 s  |
| `native-test` (Unity, uses `app`, `motion`, `thermal`, `core`) | passed | 4.8 s  |
| `stm32g0`, clean                                               | exit 0 | 5.1 s  |
| `esp32s3`, clean                                               | exit 0 | 84.2 s |
| `esp32s3`, one lib file and the target edited                  | exit 0 | 4.7 s  |

Criteria from #2:

1. All three environments build the layers from `lib/`: **pass**. The four expected symbols
   from `core`, `hal`-using `motion`, `thermal` and `app` are in the ESP32-S3 ELF.
2. `native-test` runs a Unity test across layers: **pass**.
3. A forbidden include fails the image build: **partly**. `toolhead` including `motion` in the
   `stm32g0` image failed (`fatal error: vertex/motion/Motion.hpp: No such file`) because
   `motion` is in that environment's `lib_ignore`. `motion` including `app` (upward, not in its
   `library.json`) built without complaint in `native`: the libraries share one include path,
   so `library.json` `dependencies` isolate nothing. The Python layering check stays the guard
   for rank; `lib_ignore` guards the per-image closure.
4. Language-subset flags reach the layers: **pass**. `-fno-exceptions -fno-rtti
   -fno-threadsafe-statics` appear on `lib/` compile lines in all three environments.

## Bugs found

- **`build_src_filter` is ignored by ESP-IDF.** With `src_dir = targets`, the ESP32-S3 build
  compiled every target's `main.cpp` and failed on the toolhead's. A one-line
  `targets/CMakeLists.txt` naming the entry point fixes it.
- **Strict warnings do not reach `lib/`.** `tools/pio_warnings.py` appends to `projenv`, which
  covers `src_dir` only: `-Wconversion`, `-Wdouble-promotion` and the rest were absent from
  `lib/core` compile lines on every environment. The per-library `"build": {"flags": [...]}` in
  `library.json` applies them to that layer alone and works on all three.
- **IDF's `-std=gnu++26` wins on the ESP32-S3.** It is appended after the project's
  `-std=gnu++17`, so the layers compiled as C++26. Repeating `-std=gnu++17` in a library's flags
  is dropped as a duplicate; `-std=c++17` (distinct spelling) lands last and holds. For the
  target's own sources `target_compile_options` in `targets/CMakeLists.txt` does it.
- **Toolhead compiler is GCC 7.2.1** against GCC 15.2 elsewhere (#3, see below).
- SCons decides rebuilds by content, not timestamp: touching a file does not recompile it.
- `pio_warnings.py` fires `-Wsign-conversion` inside Unity's `unity_config.c` in the test
  environment: noise, not a failure.

## Toolhead compiler (#3)

Same sources, `stm32g0` environment, `ststm32@19.7.0`, Windows, clean builds. The registry's
newest `toolchain-gccarmnoneeabi` is `1.140201.0` (Arm GNU Toolchain 14.2.Rel1, GCC 14.2.1);
`1.120301.0` (12.3.1) was not tried.

| Toolchain  | Root image (empty `main`) | Link warnings         | Layered spike image |
| ---------- | ------------------------- | --------------------- | ------------------- |
| GCC 7.2.1  | 256 B flash, 28 B RAM     | 0                     | not measured        |
| GCC 14.2.1 | 336 B flash, 28 B RAM     | 4 (newlib-nano stubs) | 408 B flash         |

- The layered spike code (six layers, `-Wall -Wextra -Wconversion -Wdouble-promotion` on the
  target's sources) builds with no compiler warning under 14.2.1.
- New with 14.2.1: four `_close`/`_lseek`/`_read` "not implemented" warnings from newlib-nano
  (`-specs=nosys.specs` did not remove them) and a linker warning about a LOAD segment with RWX
  permissions from the framework's linker script. Neither changes the image.
- The root `platformio.ini` pins `1.140201.0`.

## Step generation on the ESP32-S3 (#12)

Status: experiments 1 to 7 measured (6 with the CAN chain, see the CAN section; 7 with the
TMC2209 drivers and the motor of X), no verdict. The pass criteria, the method and the inputs are in
the issue; the measurements below are copied from its thread.

Conditions: home-built main board, ESP32-S3 QFN56 v0.2 (16 MB quad flash, 8 MB embedded
PSRAM), ESP-IDF 6.0.1, mechanism A (LCD_CAM i80 with GDMA, not a documented use of the
peripheral). No motors, drivers disabled (GPIO 8 high). Analyser: a clone Logic at 24 MHz
through `sigrok-cli`; PCNT on the three STEP pins as the independent count. STEP and DIR on
GPIO 15/16, 6/7, 4/5, marker on GPIO 2. R = 40,000 steps/s per axis, stress case 80,000.
Raw captures are not in the repository.

### Experiment 1: bring-up (code in #15)

| Item               | Result                                                              |
| ------------------ | ------------------------------------------------------------------- |
| Step clock         | 10, 5, 4, 2.5, 2, 1 MHz and 500 kHz reachable with exact dividers   |
| STEP pulse         | 2000 ns min and mean, 2042 ns max (one sample), at every rate       |
| PCNT against count | Equal on all three axes at all seven rates (21 of 21)               |
| Pulse period       | 100.008 / 200.016 / 400.033 us for 100 / 200 / 400 nominal, ~80 ppm |

- The firmware's rate estimate reads +0.4 to +0.5% because the DMA end-of-frame arrives about
  170 ticks before the last byte is clocked out. It is not a rate error.
- The ~80 ppm offset is the same at every rate, so it is the analyser or the ESP32 crystal,
  not the mechanism.
- Idle (1 MHz, 8 cases): STEP rests low after the stream ends or starves. DIR falls to 0 about
  30 us after the last byte, so `motion` must re-assert DIR at every restart. A last byte with
  STEP high at a normal end gives a 1 us pulse on all three STEP lines, so the ring must never
  end that way. After a starvation (descriptor owned by the CPU) the pins go to 0 on their own
  and that final pulse did not appear (cause not investigated). With output-always-on off,
  nothing came out in this configuration (cases 2, 4, 6, 8; not investigated).

### Experiment 2: ring and edge accuracy (code in #16)

Ring of 64 x 1 KB buffers, one end-of-frame per buffer, refilled on core 1 from a closed-form
generator (float on segment-relative time, integer tick base). 12 runs: 1, 2 and 4 MHz by
constant and trapezoid profiles at 40,000 and 80,000 steps/s on X, Y at 80%, Z at 60%.

- Ring: the end-of-frame count equals the refill count in every run, no descriptor error, no
  late pulse, up to 8,000 buffers per run. Fewest DMA-owned buffers at an end-of-frame: 63 of 64.
- Edges: exactly the commanded count on every axis (up to 120,000 per axis).

Edge error against the ideal double-precision times, after fitting offset and scale:

| Clock | Max error | RMS     |
| ----- | --------- | ------- |
| 1 MHz | 0.66 us   | 0.30 us |
| 2 MHz | 0.32 us   | 0.13 us |
| 4 MHz | 0.19 us   | 0.07 us |

- All under the 1 us criterion, also at 80,000. At 1 MHz the quantisation dominates. STEP
  width 1958 to 2042 ns. The fitted scale is +82 ppm in every run (analyser against ESP32
  clock, not separable). The stream starts 4 to 15 us after the marker rises.
- Fill cost of `refill()` alone, unloaded, from flash, not optimised, as a share of the
  buffer's playing time: 10 / 12 / 15% at 40,000 and 20 / 23 / 28% at 80,000 for 1 / 2 / 4 MHz.
  The cost per buffer scales with steps per buffer, so a faster clock costs more CPU.
- PCNT wrapped at 32,767 (40,000 read as 7,233). Fixed with watch points; after the fix PCNT
  equals the commanded count in all 36 axis-runs.

### Experiment 3: the ring under load (code in #18)

Step clock 2 MHz, ring 64 x 1 KB (32.8 ms), three axes. Load on core 0: the board as a WiFi
station on a 2.4 GHz router (power save off), an HTTP server, UDP and TCP sinks
driven from a PC on Ethernet (paced UDP at 4 MB/s, a TCP stream, two HTTP loops), PSRAM
copies, NVS writes, and a CAN node at saturation (GPIO 14 jumpered to 21, see below). The fill
runs in the GDMA end-of-frame interrupt on core 1, from IRAM and internal RAM only.

Four 20 s phases, network load throughout:

| Phase | Steps/s per axis | Extra load    | Lookahead floor | Fill interrupt max / mean | Core 1 |
| ----- | ---------------- | ------------- | --------------- | ------------------------- | ------ |
| 0     | 40,000           | none          | 63 of 64        | 66 / 61 us                | 11.8%  |
| 1     | 40,000           | PSRAM copies  | 63 of 64        | 66 / 61 us                | 11.8%  |
| 2     | 80,000           | PSRAM copies  | 63 of 64        | 114 / 107 us              | 20.9%  |
| 3     | 40,000           | PSRAM and NVS | 63 of 64        | 85 / 62 us                | 12.0%  |

PCNT equals the commanded count in every phase (up to 1,600,000 steps per axis), with no
descriptor error and no late pulse. The gap between interrupts stayed at 475 to 550 us. With
CAN at saturation (about 7,100 frames/s of 8 bytes, 143,084 frames in 20 s) the results are
unchanged.

**Edge accuracy under load** (24 MHz, trapezoids at 40,000, Y 80%, Z 60%, full load including
CAN): max 0.33 us, rms 0.13 us in three runs, against 0.32 and 0.13 us unloaded. Exact edge
counts, STEP width 1958 to 2042 ns.

**30-minute soaks**, three axes, full load (network flood, PSRAM copies, CAN at saturation
with 0 failed frames and 0 bus-off), no flash writes, 2 MHz capture of 3.79 GB each:

| Item                           | 40,000 steps/s (R) | 80,000 steps/s     |
| ------------------------------ | ------------------ | ------------------ |
| Steps per axis                 | 72,000,000         | 144,000,000        |
| PCNT against command           | Equal, all axes    | Equal, all axes    |
| Analyser rising edges per STEP | Equal to command   | Equal to command   |
| Descriptor errors, late pulses | 0, 0               | 0, 0               |
| Lookahead floor                | 63 of 64 (32.3 ms) | 63 of 64 (32.3 ms) |
| Gap between interrupts         | 474 to 550 us      | 476 to 548 us      |
| Fill interrupt max / mean      | 66.7 / 60.5 us     | 114.4 / 106.8 us   |
| Core 1 load                    | 11.8%              | 20.9%              |
| Edge gap                       | 25 to 25.5 us      | 12.5 to 13 us      |
| CAN frames, failed, bus-off    | 12,303,650, 0, 0   | 12,404,909, 0, 0   |

- No edge gap above 1.5x or below 0.5x the nominal in 216 and 432 million steps. DIR changed
  only at the start and the end, ENABLE never. Capture wall clock 1894.8 s for 1895.0 s of
  samples.
- Load scales linearly with the step rate (11.8% at 40,000, 20.9% at 80,000). Extrapolated,
  30% of core 1 is near 110,000 steps/s per axis on three axes. Experiment 5 measured 27.7% at
  110,000 steps/s.
- Fill in a task (interrupt wakes a high-priority task on core 1) with the float solver:
  longest wait from the interrupt to the start of the refill 53 us, fill 11.6% of core 1 at R,
  same lookahead floor. In experiment 6 it did not survive a flash operation (CAN section).

**What the soaks do not cover:** flash writes during the run, CAN together with flash writes,
the toolhead on the bus, the real transceiver, WiFi in AP mode, and mechanics.

### Bugs and constraints found

- **No float in the interrupt.** The trapezoid fill inside the interrupt took a `Coprocessor
  exception` on core 1: the FPU cannot be used from an interrupt on this chip. Integer maths
  (Bresenham-style remainder, exact over any length) runs fine in the interrupt. Either the
  step maths in the interrupt is integer or fixed point, or the interrupt wakes a task.
- **The GDMA interrupt must be cache-safe.** Without `alloc.flags.isr_cache_safe = 1` and IRAM
  callbacks, the NVS phase gave a lookahead floor of 14 of 64 buffers (7.2 ms) and a 25.7 ms
  gap between interrupts, the flash sector erase time. With the flag set, the NVS phase
  matches the others. This supports non-negotiable 2; it holds for this setup (cache-safe
  interrupt, data in internal RAM) and does not remove the rule.
- **The first NVS run also stopped the network receive path** (the sinks stopped counting and
  did not recover). It did not reproduce with the cache-safe interrupt. Cause not isolated.
- **Core 0 starved its own idle watchdog and the polling task** under the flood. The idle
  watchdog on core 0 was disabled for the spike. The stream on core 1 was not affected. This
  is a spike setting, not a design: non-negotiable 1 still binds the product.
- **Capture pitfalls.** The analyser capture was cut short after a flash (3 s of 62 s, 3 s of
  32 s) and once lost about 14 s without a sigrok error. `capture.py` checks the size against
  the wall clock and a capture is trusted only when they match. PulseView open blocks
  `sigrok-cli` (`LIBUSB_ERROR_ACCESS`).

### Experiment 4: fail-safe and position recovery (#12, #61)

Run on 2026-11-14 (IDF 6.0.1, no motors) in two configurations. With a flash load (#61): a task
on core 0 erasing and writing the `scratch` partition all the time, so a flash operation was
running at nearly every abort (191 and 192 of 192), 12 repetitions per group, 12 MHz capture.
Without a flash load: 25 repetitions per group, 6 MHz capture of 330 s. Part A is the underrun,
part B the e-stop (abort from a task or from a GPTimer interrupt, 40,000 and 80,000 steps/s, four
stop orders) and part C the position recovered from the DMA descriptor and the FIFO count.

| Abort from        | Build                               | Delay until it began   | Last STEP edge after the marker |
| ----------------- | ----------------------------------- | ---------------------- | ------------------------------- |
| GPTimer interrupt | `CONFIG_GPTIMER_ISR_CACHE_SAFE` off | 1 to 154 ms            | not analysed                    |
| GPTimer interrupt | IRAM-safe, table in DRAM            | 7 us median, 17 us max | 2.6 us max                      |
| Task              | either                              | about 80 to 190 ms     | 2.5 us max                      |

- With the default build the abort waits for the flash operation, from an interrupt and from a
  task: the interrupt is allocated without `ESP_INTR_FLAG_IRAM` and is masked while the cache is
  off, and the task's code is in flash. Once begun, the abort takes 3.4 to 4.2 us from request to
  return. `gdma_stop`, `onTimer` and the GPTimer handler are already in IRAM in this build
  (`CONFIG_GDMA_CTRL_FUNC_IN_IRAM`, `CONFIG_GPTIMER_ISR_HANDLER_IN_IRAM`).
- Making the interrupt IRAM-safe at first reset the board by watchdog: `abortNow` read the
  `constexpr` array `STEP_PINS`, which is `.rodata` in flash, with the cache off. The array is
  now `DRAM_ATTR`. A symbol-only check of the code does not see this (#38). The panic text was
  not seen; the cause is inferred from the reset reason, the saved PC and a static call tree.
- IRAM-safe, 96 aborts from the interrupt: the delay was 7 us median and 11 to 17 us maximum, and
  the last STEP edge came at most 2.6 us after the marker, with no event over 100 us, no replay,
  no STEP line resting high and every restart with PCNT equal to the command. Together that is
  about 20 us from the request to the last edge (a sum of the console and analyser figures), well
  inside the 100 us criterion. From a task the criterion is not met: an e-stop has to come from
  an IRAM-safe interrupt.
- Between 1 and 9 aborts per group left the last pulse cut short or open (forcing the pad low
  mid-pulse, see #54). One run with the capture; a console-only run gave the same delays.
- Part B without a flash load (16 groups of 25 aborts): the last STEP edge came at most 2.7 us
  after the marker, none over 100 us, no replay, no STEP line resting high, every restart with
  PCNT equal to the command. DIR changed at least 3.5 us before the first STEP of a restart (the
  criterion is 2 us) and held for at least 26 ms.
- Part A (24 underruns per run, 12 with the last committed byte STEP low and 12 with it high): the
  descriptor error came 31.20 ms after the marker, the time of the 61 committed buffers. The pads
  rested low at +20 and +170 ms, nothing replayed (EOF count and PCNT unchanged), PCNT equalled the
  steps handed to the ring, and every restart was correct. With the last byte STEP high the last
  pulse is left open in all 12, as experiment 1 found: the ring must not end that way.
- Part C, first evaluation: invalid. The model read the restart move's parameters and the
  overwritten ring after the group, so every position was capped at 2,000 steps. Fixed by keeping
  the axes and the ring scan of each abort. Result of the repeat: a constant lag between "read by
  the DMA" and "on the pins" fits in all 16 groups of both runs, D 210 to 284 bytes (105 to
  142 us) for the descriptor model and 167 to 242 bytes for the model that also subtracts the
  FIFO count. Of the axis-counts held out of the fit, PCNT fell inside the computed range in 287
  of 288 (flash load) and 617 of 624 (no load) for the descriptor model, and within one step of
  its middle value in 282 of 288 and 615 of 624; none was off by more than 2. The ring scan agreed
  with the generator in all 288 and 624 checks. One descriptor (64 B, 32 us) spans 1.3 steps at
  40,000 steps/s, so one step is the resolution. The FIFO model is a little closer (280 and 617)
  but not needed. This is the evidence for #32. One run of each; part C by console only.

### Experiment 5: cost and RAM beside the network stack (#12)

Run on 2026-11-14 (IDF 6.0.1, no motors, `exp5` environment, console only, one run). The loads
of experiment 3 on core 0: the board as a WiFi station, an HTTP server, a paced UDP flood, a TCP
stream and HTTP request loops from a PC on Ethernet, PSRAM copies, and the CAN chain in self-test
on the real transceiver. Three axes, ring of 64 x 1 KB, fill in the interrupt on core 1, three
phases of 20 s.

| Steps/s per axis | Core 1 load | Fill interrupt max / mean | Lookahead floor | PCNT  |
| ---------------- | ----------- | ------------------------- | --------------- | ----- |
| 40,000           | 11.8%       | 66 / 60 us                | 63 of 64        | exact |
| 80,000           | 20.8%       | 113 / 106 us              | 63 of 64        | exact |
| 110,000          | 27.7%       | 151 / 142 us              | 63 of 64        | exact |

Internal RAM (heap, 8-bit internal) at each stage:

| Stage                                        | Free      | Largest block | Lowest since boot |
| -------------------------------------------- | --------- | ------------- | ----------------- |
| Boot                                         | 320,627 B | 225,280 B     | 320,627 B         |
| Network started, not yet joined              | 241,843 B | 167,936 B     | 241,827 B         |
| Ring allocated (64 KB, 768 B of descriptors) | 174,951 B | 98,304 B      | 170,795 B         |
| Network joined                               | 171,851 B | 98,304 B      | 169,223 B         |
| End of the phase at 40,000                   | 154,535 B | 40,960 B      | 106,215 B         |
| End of the phase at 110,000                  | 152,387 B | 75,776 B      | 103,283 B         |

- Criterion 6 of #12 is met: the fill at R takes 11.8% of core 1 (limit 30%) and the ring fits in
  internal RAM beside the WiFi station and the HTTP server, with 103 KB free at the lowest point
  of the run out of 320 KB. The WiFi station and HTTP server cost about 79 KB at start-up, the
  ring and its descriptors about 67 KB, and the connection and traffic about 70 KB more at the
  worst moment.
- The load scales linearly with the rate (about 0.23% of core 1 per 1,000 steps/s). 27.7% at
  110,000 steps/s measures what experiment 3 had extrapolated; 30% would come near 120,000
  steps/s, which is an extrapolation beyond the measured range.
- The largest free block fell to 41 KB after the first phase and recovered to 70 to 76 KB, so a
  later allocation of a large contiguous block is not guaranteed.
- CAN: 0 failed frames and 0 bus-off in the three phases (421,502 frames in all).
- Not covered: SD card, the TMC UART and a planner (#22). The static RAM of the image is 48 KB
  of 327 KB. The UDP flood reached the board only in part (about 59 MB counted by the board
  against 440 MB sent in 110 s) and the PC script logged 4 HTTP errors; neither was investigated.

### Verdict (#12)

It was decided on 2026-11-21 that mechanism A (LCD_CAM i80 fed by GDMA from a ring of bytes) is
adopted and that B and C are not run, because A meets the six criteria of the issue at
R = 40,000 steps/s. [ADR 0002](../adr/0002-step-generation.md) is accepted. The figures are those
of the sections above; each is of one run or of the runs named there.

| Criterion           | Limit                                | Measured                                                          |
| ------------------- | ------------------------------------ | ----------------------------------------------------------------- |
| 1. Accuracy         | edge 1 us, pulse 2 us +/- 100 ns     | 0.32 us at 2 MHz (rms 0.13); pulse 1.958 to 2.042 us              |
| 2. Continuity       | 30 min, count exact, no extra edge   | two soaks at R and 2R: PCNT and analyser equal to the command     |
| 3. Lookahead margin | at least 2x the worst refill gap     | floor 63 of 64 (32.3 ms) against a gap of at most 0.55 ms         |
| 4. Fail-safe        | last edge within 100 us, rests low   | about 20 us from an IRAM-safe interrupt; 80 to 190 ms from a task |
| 5. Direction timing | at least 2 us before, 2 us after     | at least 3.5 us before the first STEP, held at least 26 ms        |
| 6. Cost             | at most 30% of one core, ring in RAM | 11.8% of core 1 at R; 103 KB of internal RAM free at the lowest   |

- **Criterion 4 holds only from an IRAM-safe interrupt.** From a task it is not met, so the e-stop is
  requested from an interrupt (ADR 0002). After an underrun the lines rest low and nothing replays
  (experiment 4, part A).
- **Not settled by the verdict:** between 1 and 9 aborts per group of 25 leave the last pulse cut
  short (#54); the default chopper mode of the drivers; the single flash write gate (#35); and the
  last step of the method, three drivers and motors for a few long moves, which was run for the
  motor of X only, loose (experiment 7B).
- The 80,000 steps/s of the stress case is measured and reported: the fill takes 20.9% of core 1 and
  27.7% at 110,000, and the criteria held at 80,000.

## TMC2209 UART protocol (#12, experiment 7A)

Run on 2026-11-15 (IDF 6.0.1, `spikes/tmc-uart`, main board). The motor supply (VM) on, a 12 V bench supply (the final machine uses 24 V),
`DRIVER_ENABLE`
held high so the driver outputs were off, three TMC2209 wired, a motor on X only. The TMC2209 does
not answer on the UART without VM. Items 1 to 4 of the definition in #12; item 5 (the same traffic
with the step ring running) is in the last item of this list.

- **Scan:** addresses 0, 1 and 2 answer with `IOIN` version `0x21` (TMC2209) at 115,200, 57,600
  and 250,000 baud; address 3 is silent. At 9,600 baud no driver answered within the 15 ms the
  test waits. Which address belongs to which axis is not known from the UART alone.
- **Registers:** `GCONF` 0x101 and `GSTAT` 0x1 on all three; `PWMCONF` 0xC80D0E24; `DRV_STATUS`
  without temperature or short flags. A write to `PWMCONF` reads back and raises `IFCNT` by one;
  a write with a wrong CRC changes neither.
- **Microstep as wired:** `CHOPCONF` reads a microstep resolution of 8 at address 0, 32 at address
  1 and 64 at address 2. On the TMC2209 the pins MS1 and MS2 set both the UART address and the
  resolution while `mstep_reg_select` is 0, which fits these values (address 0 is 1/8, 1 is 1/32,
  2 is 1/64). The steps per millimetre of the axes follow from it and are not the single 80
  assumed in #12. To be confirmed by counting steps with `MSCNT`.
- **Reliability:** 1,000 iterations of four transactions per driver (read `IOIN`, write
  `PWMCONF`, read it back, read `IFCNT`), three drivers:

  | Baud    | Transactions | Faulty | Reply wait after the echo, min / mean / max |
  | ------- | ------------ | ------ | ------------------------------------------- |
  | 115,200 | 12,000       | 0      | 1,550 / 1,612 / 1,633 us                    |
  | 250,000 | 12,000       | 0      | 717 / 746 / 761 us                          |
  | 500,000 | 12,000       | 0      | 362 / 376 / 388 us                          |

  Faulty counts a missing echo or reply, a short or wrong-header reply, a bad CRC, a different
  echo, a wrong version, a read-back mismatch and an `IFCNT` that did not rise by one.
- **First runs:** the first two runs of the first build failed (short replies, then a different
  echo, on every address) and the third passed. Five restarts of the board and four resets in the
  middle of traffic then each gave a correct first scan. The cause of the first two failures is not
  isolated; a host logger resetting the board while the test ran and a flash just erased are the
  candidates.
- **Steps counted at the driver, beside the step ring (7A+):** `exp7` environment of
  `spikes/step-generation` (the ring of experiment 3, no network). `MSCNT` of each driver is read
  over the UART before and after a phase of steps with `DRIVER_ENABLE` high; the difference must
  equal the PCNT count times 256 divided by the microsteps per step, modulo 1,024. The step counts
  (100,005, 200,015 and 400,015) are not multiples of the cycle. Run on 2026-11-15; the first run
  of the build printed nothing after the start of the first phase and was not explained, the second
  is the one reported.
  - The driver counts steps with the outputs disabled, so the check needs no motor and moves
    nothing.
  - **Address to axis:** address 0 is X (1/8 microstep), 1 is Y (1/32), 2 is Z (1/64): each
    single-axis phase changes only its own address. The steps per millimetre of the three axes
    therefore differ as wired (the pins MS1 and MS2 select the resolution).
  - **Direction:** DIR high (X and Z) decreases `MSCNT`, DIR low (Y) increases it.
  - **Counting:** in 6 phases and 18 comparisons (each axis alone at 20,001 steps/s for 5 s, all
    three at 40,003, with and without UART traffic, and at 80,003 steps/s) every `MSCNT`
    difference equals the prediction from the PCNT count: no step lost or added at the driver at
    the rate R and at twice R, and the two drivers not commanded did not move (no crosstalk on
    the step lines).
  - **UART beside the stream (item 5):** the same phase at R without and with traffic (12,126
    reads in 5 s, about 2,400 per second at 500,000 baud, 0 errors): lookahead floor 63 of 64
    both, fill interrupt maximum 63.4 and 64.3 us, core 1 load 11.8% and 11.9%, interrupt gap
    509.6 to 514.4 us and 508.3 to 515.7 us. The spread of the gap in the phases without traffic
    was 510.6 to 513.4 us, so the 1.3 us of difference is of the order of the run-to-run spread.
  - Not covered: the motor side of X (current, DIR timing under load, e-stop with the motor),
    which is 7B, and the network load together with the UART traffic.
- Criterion of 7A met: 0 missing replies and 0 wrongly accepted CRC in 12,000 transactions per
  baud rate, and no change in the lookahead floor beside the step ring. Not covered: 7B.

### Experiment 7B: the motor of X (#12)

Run on 2026-11-15 (IDF 6.0.1, `exp7b` environment of `spikes/step-generation`: the ring of
experiment 3 with the fill in a task, no network). One motor, on X, loose on the bench (no
mechanics, no load, no end stop), VM 12 V from a bench supply (the final machine uses 24 V), 1/8 microstep as wired, 40 steps per millimetre assumed
for a belt. `DRIVER_ENABLE` is lowered only after every driver answered and the current was
written over the UART and counted by each driver (`IFCNT` up by two), with `PDN_UART` disabled.
Each move is a trapezoid from 0 to the peak in 0.5 s, then back down (acceleration twice the peak,
in steps/s squared). Five or six out-and-back pairs from 30 to 720 rpm (1,600 steps per revolution)
with the driver kept enabled in between, then an e-stop. In runs B to E the board paused 12 s after
each pair for a look at a mark on the shaft.

| Run | Mode        | Current                                     | Mark returned                      | Stalled                             |
| --- | ----------- | ------------------------------------------- | ---------------------------------- | ----------------------------------- |
| A   | stealthChop | half of the scale VREF sets (not known)     | no look at the shaft per pair      | recalled from pair 3, not confirmed |
| B   | stealthChop | half of the scale VREF sets (not known)     | 120, 240 rpm (30 rpm not recorded) | 480, 720 rpm                        |
| C   | stealthChop | `IRUN` 15, internal reference, about 0.88 A | 30, 120, 240, 360 rpm              | 480, 720 rpm                        |
| D   | spreadCycle | `IRUN` 17, internal reference, about 0.99 A | 30 to 480 rpm                      | 720 rpm, near the end               |
| E   | spreadCycle | `IRUN` 15, internal reference, about 0.88 A | **all six, 30 to 720 rpm**         | none                                |

The internal reference (`i_scale_analog` off) with R_SENSE 0.11 ohm gives about 1.77 A RMS at the
full scale of 31 (`IRUN` 15 is 0.88 A, 17 is 0.99 A; the motor is 1 A nominal, 1.2 A peak). The
two runs in spreadCycle (`GCONF` bit 2) are the only ones that held 480 rpm; run E held 720 rpm
at the lower current, run D stalled at 720 rpm near the end of the move at the higher one, so the
720 rpm result is at the margin and is one run each.

- **Steps at the driver:** in every phase of runs B to E (11 to 13 per run) the `MSCNT` difference
  equals the PCNT count times 32 (1/8 microstep), modulo 1,024, in the right direction (DIR high
  decreases it), and returns to its start after every pair, the stalled ones included. The `MSCNT`
  of Y and Z did not change in any phase, with all three drivers enabled and X moving. The ring ran
  with a lookahead floor of 63 of 64, 0 descriptor errors and 0 late pulses in every phase; a
  refill woke its task within 20 us.
- **Stall:** the limit with the motor loose is set by the chopper mode, not by the current in the
  range tried (half scale of an unknown VREF, 0.88 A and 0.99 A all stalled between 360 and 480 rpm
  in stealthChop). At 40 steps per millimetre 480 rpm is 320 mm/s and 240 rpm 160 mm/s on X with
  no load. No driver flag was set in any run (no over-temperature, short or open load), `cs_actual`
  equal to the requested `IRUN`. The StallGuard readings below 32 rose in some stalled moves and
  not in others: it is not a stall detector in these conditions. The loose motor has no load, so
  the limit under the mechanics of the machine is not measured.
- **E-stop with the motor:** requested 1 s after the start of a move at 6,402 steps/s, the stream
  stopped with 4,681 of 9,602 steps in every run and the driver's `MSCNT` equalled that count (no
  step after the stop). How the shaft behaved was not recorded.
- **Drivers silent:** the first attempts at 7B found all three drivers silent on the UART (and the
  7A run before them showed corrupted bytes, bits that were 1 read as 0). The `IFCNT` was 0 when
  they answered again, which points to a power cycle of the drivers. The cause of the bad state is
  not isolated; the firmware enables the drivers only after a verified current write for this
  reason.
- **The supply was 12 V, not the 24 V of the final machine.** The speed a motor holds rises with the
  supply voltage (more voltage drives the current through the winding inductance at a higher
  step rate), so the limits above are for 12 V and the machine at 24 V is expected to hold more.
  How much, and whether spreadCycle still holds more than stealthChop at 24 V, is not measured.
- Not covered: the same runs at 24 V, a load or the mechanics, the real current of the drivers (VREF was bypassed, R_SENSE
  taken as 0.11 ohm and not measured), motors on Y and Z, heating over a long run, and which mode
  the machine uses by default (spreadCycle for torque against stealthChop for noise, or a speed
  threshold between them, `TPWMTHRS`).

## CAN on the main board (#17)

Status: bus-off cause found. The TWAI interrupt survives flash operations with two sdkconfig
options. The real transceiver works in self-test and in normal mode with no node to ACK. The
toolhead powered on the bus and a bus-off recovery are open.

### Findings

- **Bus-off with no transceiver.** With GPIO 14 and 21 unconnected (no SN65HVD230 on the bench
  board) the controller reads its own bits back on RX even in self-test mode, so a floating RX
  counts every bit as an error and the node is bus-off after about 32 frames. A jumper from
  GPIO 14 to 21 stands in for the transceiver.
- **`_node_queue_tx` assert** ("should always get frame at this moment") when queueing from a
  task. A race in the IDF 6.0.1 driver, read from its source: the transmit-done interrupt can
  take the queued frame and finish it before the driver's second check of `hw_busy`, which then
  succeeds on an empty queue. Espressif removed the assert on `master` (`10273d3`, 2026-05-26);
  v6.0.1 and v6.0.2 still have it, and the release with the fix was not found. Chaining the next
  frame from the `on_tx_done` callback gave about 7,100 frames/s of 8 bytes at 1 Mbit/s with no
  failure and no bus-off; that this avoids the race (`hw_busy` is still set there) is an
  inference. Waiting for each frame from the task avoided it at about 2% bus load.
- **Cache safety.** The default TWAI interrupt is not cache-safe: in the NVS phase of
  experiment 3 the frame chain stopped while the step stream was unaffected.

### Experiment 6: flash operations during motion

Three axes at 40,000 steps/s (one phase at 80,000), ring of 64 x 1 KB (32.8 ms of lookahead), no
motors, CAN chain on GPIO 14 jumpered to 21. Five 20 s phases per run: baseline, NVS commits,
4 KB erase, 64 KB erase, 4 KB erase at 80,000. Console and 12 MHz captures, 2026-11-14.

| Phase                  | CAN gap, default TWAI | CAN gap, IRAM-safe | Task fill: gap between refills |
| ---------------------- | --------------------- | ------------------ | ------------------------------ |
| 0 baseline             | 0.15 ms               | 0.14 ms            | 0.52 ms, pass                  |
| 1 NVS commits          | 28.3 ms               | 0.16 ms            | 34.8 to 40.0 ms, fail          |
| 2 4 KB sector erase    | 26.0 ms               | 0.16 ms            | 73.0 to 76.8 ms, fail          |
| 3 64 KB block erase    | 146.0 ms              | 0.30 ms            | 145.6 to 163.3 ms, fail        |
| 4 sector erase, 80 kHz | 26.4 ms               | 0.16 ms            | 98.9 to 113.3 ms, fail         |

CAN gap is the longest between transmit-done callbacks. The task-fill column is the range of
four runs; the interrupt fill passed every phase (floor 63 of 64, PCNT equal to the command,
core 1 at 11% and 19.5%).

- **Default TWAI:** the chain stalled for as long as each operation lasted and resumed, with 0
  failed frames and 0 bus-off. The earlier "stopped" was not reproduced.
- **IRAM-safe** (`CONFIG_TWAI_ISR_CACHE_SAFE`, `CONFIG_TWAI_IO_FUNC_IN_IRAM`,
  `CONFIG_FREERTOS_IN_IRAM`): about 154,600 frames per phase, 0 failed, 0 bus-off, gap 0.14 to
  0.32 ms over repeated runs.
- **Task fill:** the task stalls for longer than the lookahead in every flash phase, so the
  floor is 0, a descriptor error comes 0.04 to 0.09 s in and PCNT stops at 800 to 2,700 steps.
  CAN stays alive. An early NVS reading of 8.1 ms, below the lookahead, was measured from the
  last interrupt, which stops at the first descriptor error, and under-reports the stall by up
  to the lookahead (#64). Ring sizing for a task fill would have to cover about 61 ms (NVS) and
  163 ms (64 KB erase) before margin; not decided (#22).
- **Flash operations:** longest NVS 61 ms, 4 KB erase 37 ms, 64 KB erase 163 ms.
- **STEP width at 24 MHz** (10 s windows: baseline, 4 KB and 64 KB erase): every pulse 1.958 to
  2.042 us, mean 1.9995 to 2.0000 us on all axes.

### Real transceiver

SN65HVD230 on GPIO 14 / 21, no jumper, 62 ohm read on the bus with the power off (the module's
120 ohm termination and the toolhead board's in parallel). The toolhead's CAN lines were on the
cable and the toolhead unpowered, so its transceiver was on the bus without a node that can ACK.
That is not an empty bus; whether an unpowered CAN input loads the line was not measured. The
experiment 6 phases, IRAM-safe TWAI, fill in the interrupt, console only, one run per mode.

| Mode           | Frames per phase      | Failed | Bus-off | Node state at the stop | Gap          |
| -------------- | --------------------- | ------ | ------- | ---------------------- | ------------ |
| Self-test      | about 158,200 sent    | 0      | 0       | error-active, TEC 0    | 0.13-0.31 ms |
| Normal, no ACK | 0 sent, about 150,000 | all    | 0       | error-passive, TEC 128 | 0.14-0.32 ms |

- Self-test (`exp6_can_xcvr_selftest`): no failed frame and no bus error, so the transceiver,
  the wiring and the termination work as far as the node can tell. Steps unaffected: PCNT equal
  to the command, floor 63 of 64 in every phase.
- Normal mode (`exp6_can_xcvr_normal`): every frame fails for lack of an ACK and the node settles
  in error-passive with TEC 128 and does not go bus-off, as the protocol rule for ACK errors of
  an error-passive transmitter predicts. The chain from the callback ran about 750,000 failed
  frames with no assert. Its `RESULT PASS` does not count CAN failures.
- The bus-off of 2026-11-08 was the floating RX, not the absence of the toolhead.
- Not covered: the toolhead powered (#19), a bus-off recovery (none occurred), the CAN_TX and
  CAN_RX signals on the analyser.

### Measurement notes

- STEP Y showed missing or extra edges in two 12 MHz captures, as bursts of random-width pulses
  while PCNT was exact; after the analyser wiring changed, two full captures had exactly
  4,800,000 pulses of 2 us per axis. Cause on the analyser side, not isolated. Captures were
  also cut short when the drive filled; `capture.py` caught it.
- A review of the experiment 6 code (#62) found five flaws that touched the flash durations and
  end-of-phase gaps: open CAN gap taken after the flash wait, a stale idle flag, failed
  operations timed into the statistics, step 1 one period late in the interrupt variant, and the
  analyser's marker burst band. Fixed in `262540a` and `4641e39`; all five environments ran
  again with the same results (console only for `exp6_isr` and `exp6_task`). A 12 MHz capture
  agreed with the console, with step 1 at 20,001 us (X) and 20,005 us (Z) after the DIR edge.
  The analyser still counts a boot edge as a phase, shifting its labels by one. One 254.6 ms
  task-fill reading, longer than its phase, was probably a refill counted after the DMA
  stopped; the counter changed and two later runs did not repeat it.
- The end-of-phase handshake took two attempts: clearing the idle flag first still allowed a late
  operation in a host model of the interleavings (`tools/test_flash_handshake.py`). The task now
  counts its loop iterations and `runPhase` waits for the count to grow; the model finds no late
  operation. The bench cannot provoke the race: 0 late operations in 15 phases is the absence of
  a failure, not a proof.

## TWAI to EBB42 link (#19)

Status: questions 1 (link), 2 (clock) and 4 (loss) measured on 2026-11-19, each within the
criteria as proposed in the issue, whose values are not confirmed. Question 3 (extruder step
delivery) is modelled on the host, and option A is measured on the bench: the step interrupt on
the toolhead alone, and the segments over CAN against the main board's marker (the skew of
criterion 3 and the bus load, within the proposed limits) and its stop when the stream ceases
(criterion 4, at the limit as in L4, for a stream that ceases, a cable pulled and a restart of
the main board). Option B was not run on the bench; option A is adopted
(ADR 0006). The code is `spikes/can-link/`, one environment per experiment and board.

### Setup

- Main board on its USB port; EBB42 over USB DFU, powered from USB (the SN65HVD1050 runs from
  5 V), heaters disconnected, no motor, termination as built. Analyser at 8 MHz (0.125 us per
  sample); a 24 MHz capture lost samples (198 MB of 1.44 GB) and was discarded.
- The EBB42 starts its program only after a reset following the DFU download. Before the reset
  the main board went bus-off every 1.3 s with no status seen: the no-acknowledge pattern of #17.
- PA13 is not reachable on any header of the EBB42, so the toolhead marker is driven on PA13 and
  mirrored on PB3 (`board::markerHigh`, `markerLow`). PB3 is not in `hardware.md`.

### L1: link (criterion 1)

Planned traffic of 1,000 frames/s each way for 600 s, then 600 s of saturation from the main
board. Both nodes stayed ACTIVE with `tec` and `rec` at 0.

| Phase                        | Frames                                     | Lost | Duplicates | Out of order | Corrupt | Bus-off |
| ---------------------------- | ------------------------------------------ | ---- | ---------- | ------------ | ------- | ------- |
| Saturation, main to toolhead | 4,205,829 sent, all received (7,009/s)     | 0    | 0          | 0            | 0       | 0       |
| Toolhead to main             | 599,985 sent, all received                 | 0    | 0          | 0            | 0       | 0       |
| Planned, line 600/600 s      | 599,960 (main) and 599,521 (toolhead) sent | 0    | 0          | 0            | 0       | 0       |

The firmware's verdict is "within the proposed limits" (lost 0, bus-off 0, length reached).

- The log starts at about 100 s of the planned phase, so the planned-phase summary block is
  missing; its row is the last console line.
- The toolhead counted 88 transmit refusals for a full TX FIFO, all in the planned phase. Those
  frames were never sent and so are not lost frames. The cause is not investigated.
- The main board counted 40 refusals for a full queue, present from the start and not growing,
  and 1,838 bus errors during saturation with `tec` at 0 and no bus-off.
- Latency under load was not measured.

### L2: clock (criterion 2; evidence for #33)

Capture of 700 s, 670 s analysed after the first 30 s. All 69,997 main markers paired with a
toolhead marker.

| Measure                      | Result                    | Proposed limit |
| ---------------------------- | ------------------------- | -------------- |
| Largest absolute offset      | 4.750 us                  | 50 us          |
| Mean offset                  | -4.002 us                 | 50 us          |
| Peak to peak about the trend | 4.875 us (sigma 0.310 us) | 20 us          |
| Drift over 670 s             | 0.00 ppm                  |                |

The mean offset is the same, about -4.0 us, in every 60 s block: a fixed latency of the
toolhead's compare interrupt, which `L2_SYNC_BIAS_NS` (zero) would remove. The resolution is
0.062 us per edge and the analyser's crystal is locked to neither board. The console showed
`locked=1`, `dropped=0` and `marker_late=0` for the whole run, with about 7,190 pairs used.

- No pair was dropped, so no run of outliers occurred on a healthy link. The bound of 8
  consecutive outliers that re-locks the estimator (#50) is therefore not measured, only not
  reached by mistake.
- The late-alarm recovery of #60 was not exercised in this run (`marker_late` stayed at 0); it
  is in "Late marker interrupt (#60)" below.
- The capture began about 75 s into the run, so the estimator's warm-up is not in it.

### L4: loss (criterion 4)

The first run was invalid. The script waited 100 ms after each RESUME, longer than the 20 ms
timeout, so the toolhead latched again before any pulse and ignored every run frame
(`pulses=0`, `last_stop_gap=20001 us` counted from the RESUME). The counters the script expects
(`stops=4`, `resumes=4`) matched and hid the fault. The wait was removed in `da6464b`.

In the second run four stops were measured on the analyser, from the rise of the marker on the
main board (transmit-done of the last frame) to the end of the last pulse on the toolhead:

| Stop | Last pulse ends after the last frame | Pulses after the stop | Stayed stopped without RESUME |
| ---- | ------------------------------------ | --------------------- | ----------------------------- |
| 1    | 19.857 ms                            | 0                     | yes                           |
| 2    | 19.557 ms                            | 0                     | yes                           |
| 3    | 19.780 ms                            | 0                     | yes                           |
| 4    | 20.000 ms                            | 0                     | yes                           |

Of the 100 pulses of the last frame, 40 were played and 60 discarded, as a 20 ms timeout at
500 us per pulse gives. No stale pulse played when frames came back without a RESUME.

The proposed limit equals the timeout, so the result is decided by microseconds: three stops are
under 20 ms and one is at 20.000 ms. The last pulse ends up to one pulse period (500 us) before
the latch, and one that starts just before it lasts 50 us more, so the latency is the timeout
plus that quantisation. It is proposed that the criterion be restated as the timeout plus one
pulse period; this is not decided.

- The cable-pull variant was not run.
- The offset between the marker (transmit-done on the main board) and the toolhead's receive
  time was not measured.
- The D0 channel shows 804 rising edges of which 4 are real markers (high for about 2 s); the
  rest is noise on the channel, cause not investigated. `analyze_clock.py --mode loss` counts
  every edge as a cycle and so reports "no pulse around the marker" for the spurious ones.

### Fatal blink with the watchdog (#49)

`toolhead_link_initfail` forces `can_driver::init` to fail so that `fatalBlink` runs with the
IWDG (about 1 s) already started. D1 on PB3 for 10 s: 37 complete pulses of 251.03 ms (250 ms
plus the HAL tick and the analyser's clock error), none more than 5% off, no gap, so no reset in
ten times the watchdog timeout. The fix is in `81628c7`; the check is in `1d27893`. The code
before the fix was not flashed, so it was not shown on the bench that it fails this check, and
the failure was forced in software rather than produced by a real FDCAN fault.

### Late marker interrupt (#60)

`main_clock_late` holds the marker interrupt 200 us after it is entered, once every 5 s, so the
falling-edge alarm of that pulse is set behind the counter. In 120 s the main marker never
stopped: `marker_edges` grew at 200 a second to the end, and the capture has 9,000 markers in
90 s with a period of 9.817 to 10.185 ms and no gap over 15 ms. Each injection shows as two late
edges (`marker_late` rises by two, `marker_max_late_us` 185) and as a pulse of 10.9 to 11.0 us,
spaced exactly 5.000 s; the toolhead's offset reaches -188 us on those edges against about -4 us
elsewhere. The fix is in `5299820`, the image in `56342af`. The code without the guard was not
flashed, and the delay is made in the interrupt, not by a flash operation. During the run the
toolhead's estimator dropped 8 pairs, against none in about 7,190 pairs of the run without
injection; whether the injection causes this was not investigated.

### L3: extruder step delivery, host model (question 3)

Run on 2026-11-20 with `spikes/can-link/sim/l3_sim.cpp` (`19cdb19`). **It is a model, not a
measurement.** No firmware for question 3 exists and nothing of it ran on the bench.

Inputs and decisions:

- It was decided that both options are tested, not adopted: A, timestamped batches of steps
  played against the toolhead's mapped clock, and B, rate updates.
- The design rate is 13,000 steps/s (1/16 microstep). The earlier project used 1/8 microstep,
  which gives 6,500 steps/s; 26,000 steps/s is used as a stress.
- PD0, the STEP pin, is not reachable for the analyser. The reachable pins are PD3, PB3, PB4,
  PB9, PB7, PB5 and PB6; PB4 is reported free and would carry a mirror of STEP. It is not in
  `hardware.md` and is checked before it is driven.

Model. A: each frame is one segment of 8 bytes (interval 16.12 fixed point in ticks, change of
interval per step as s16 in 2^-16 tick, count in 12 bits, 8 bits of flags) replayed in integer
arithmetic by the toolhead; an anchor frame carries the tick of a virtual previous step. A
greedy encoder lengthens each segment while every step stays within a tolerance of its planned
time (1, 5 or 25 us). The frames are decoded from their fields alone and compared with the
encoder's own replay. B: the main board sends the mean rate of each interval (1 or 5 ms, 1/256
step/s resolution), the toolhead integrates it with its clock 24 ppm fast (the skew of L2), and
its phase is reset to the planned one every 100 ms. Six profiles: a constant rate, a trapezoid
of 0.3 s ramps, the same with a pressure advance kick of +/-20% at the ramps, stop and go, a
slow rate (rate/50) and a 10% ripple at 50 Hz. The bus load takes 142.7 us per frame, from the
saturation run of L1 (7,009 frames/s).

At 13,000 steps/s:

| Profile             | A frames/s at 1, 5, 25 us | B 1 ms: error all steps, fast steps | B 5 ms: error all steps, fast steps |
| ------------------- | ------------------------- | ----------------------------------- | ----------------------------------- |
| Constant            | 6, 6, 6                   | 2.7 us, 2.7 us                      | 2.7 us, 2.7 us                      |
| Trapezoid           | 75, 69, 114               | 182 us, 3.0 us                      | 384 us, 21.8 us                     |
| Pressure advance    | 65, 71, 74                | 242 us, 2.6 us                      | 293 us, 16.6 us                     |
| Stop and go         | 83, 73, 141               | 242 us, 3.1 us                      | 845 us, 60.1 us                     |
| Slow (rate/50)      | under 1                   | 2.5 us, 0.0 us                      | 2.5 us, 0.0 us                      |
| Ripple 10% at 50 Hz | 510, 310, 160             | 6.6 us, 6.6 us                      | 74.0 us, 74.0 us                    |

- The error of A is the tolerance given to the encoder (1, 5 or 25 us), so it holds by
  construction; what A costs is frames: 0.1% to 7% of the bus at 13,000 steps/s, with every case
  at 26,000 steps/s from 13 to 319 frames/s except the ripple (about 510). The largest load of
  any case is 42.3%, the ripple at 6,500 steps/s with a tolerance of 25 us, a profile with no
  counterpart in an extruder.
- B sends 1,010 frames/s (14% of the bus) with 1 ms updates and 210 frames/s (3%) with 5 ms
  updates, counting a phase reconciliation every 100 ms.
- "Fast steps" are those closer than twice the design interval, the steps "at the design rate"
  of criterion 3. The errors of B over all steps are hundreds of microseconds because of the
  slow steps at the start of a ramp from rest: a position error of a few thousandths of a step
  is a large time error where the steps are far apart. At the design rate B with 1 ms updates
  stays near 3 us and B with 5 ms updates reaches 17 to 74 us.
- The error of the clock map between the boards (about 4.9 us peak to peak, L2) adds to every
  figure; interrupt latency does not appear in them.

Limits of the model:

- The greedy encoder does not find the fewest frames, so the frames of A are an upper bound and
  are not monotonic in the tolerance (a tolerance of 25 us sometimes needs more frames than 1 us).
- The resynchronisation anchor is placed at segment boundaries only, so a long constant segment
  carries none; bounding the duration of a segment would add at most 10 frames/s.
- B is modelled in its best form: the exact mean rate of each interval and an exact phase at each
  reconciliation. Quantisation and arrival jitter of a real implementation are not in it.
- The load of the step interrupt at 13,000 steps/s on the Cortex-M0+, the queue and its RAM, lost
  frames and the heartbeat that keeps the 20 ms stop of L4 from latching with a full queue are not
  modelled. The first two decide between the options and depend on the footprint of #24, which is
  not measured.
- The skew against the XYZ steps of the main board enters only through the map; the criterion
  measures a pin of each board on the analyser.

Next, on the bench: a mirror of STEP on PB4 and the main board's reference marker on the
analyser with the driver disabled (PD2 high, no motor), then the interrupt load of the toolhead
playing segments at 13,000 steps/s. The decision between A and B is not made.

### L3: step interrupt on the toolhead (question 3, option A)

Measured on 2026-11-20 with `toolhead_l3` (`350642e`): the toolhead plays the segment tables of the
host model at 13,000 steps/s with no CAN, and the main board is not connected. The image is 22 KB
of flash and 732 bytes of static RAM. The analyser at 8 MHz reads STEP mirrored on PB4 (D0; PB4 is
reported free and is not in `hardware.md`) and PB3 held high for the length of the interrupt (D1),
so the duty of D1 is the CPU load of the step path. PD0 is not touched and the driver stays
disabled (PD2 high); no motor. The pulse is made by two compares of TIM2 at 2 MHz, which is two
interrupts per step. A capture of 25 s held four complete runs (the constant rate twice) and a
fifth cut by the end of the capture, which does not count.

| Profile             | Steps (table)   | Duty of the interrupt | Rise interrupt, mean and longest | Fall interrupt | Step time against the table |
| ------------------- | --------------- | --------------------- | -------------------------------- | -------------- | --------------------------- |
| Constant, 13,000/s  | 39,000 (39,000) | 5.0%                  | 3.33 us, 10.62 us                | 0.48 us        | at most 0.11 us, sigma 0.04 |
| Pressure advance    | 55,510 (55,510) | 3.8%                  | 3.35 us, 10.62 us                | 0.48 us        | at most 0.15 us, sigma 0.04 |
| Ripple 10% at 50 Hz | 25,999 (25,999) | 5.1%                  | 3.41 us, 10.62 us                | 0.48 us        | at most 0.11 us, sigma 0.04 |

- Every complete run has the table's step count; the second constant run equals the first. The
  step interval of the constant rate is 76.38 to 77.12 us.
- The step path costs about 3.85 us a step (the two interrupts), 5% of the CPU at 13,000
  steps/s; 10% at 26,000 steps/s is an extrapolation, not a measurement. The longest interrupt,
  10.62 us, is at the change of segment (a 16-byte copy and the 64-bit arithmetic of the model)
  and is 14% of the step interval at the design rate.
- The step times, after removing a linear drift of +107 ppm (the toolhead's crystal against the
  analyser's), are within 0.15 us of the tables, about the resolution of the capture (0.125 us).
  No step was late: a late step is moved ahead of the counter and would show as a short interval.
- The STEP pulse is 3.25 to 11.38 us wide, 4.05 to 4.13 us on average, against 2 us by design:
  the interrupt that makes the rise lasts longer than the 2 us to the fall, so the fall waits for
  it. 4 us is accepted by the driver, but it is a flaw of the two-interrupt form; a pulse made by
  the timer in hardware would remove it and halve the entries.

Not in these figures: the CAN receive path of the segments (70 to 500 frames/s in the model), the
heartbeat, the temperature loop and any other task of the toolhead; the interrupt runs from flash
and includes two stores of the busy pin; the analyser's script was first checked on a synthetic
capture and needed one fix on the real one (a single stray edge was taken for a run; `c67227c`).
Option B was not run on the toolhead, and the skew against the XYZ steps of the main board, the
criterion itself, was not measured: the main board was not part of the run.

### L3a: step segments over CAN against the main board's marker (question 3, option A)

Measured on 2026-11-20 with `main_l3a` and `toolhead_l3a` (`9918330`). The main board sends
SYNC and FOLLOW_UP as in L2, sends each frame of a table (an anchor or a segment, 8 bytes) 60 ms
before the first step it brings into play, and raises GPIO 2 (D0) at the planned time of every
100th step on its own clock: the stand-in for an XYZ step. The toolhead places an anchor on its
clock with its estimate of the main board's time, plays the segments in the step interrupt of the
previous experiment and pulses PB4 (D1), with PB3 (D2) high for the length of that interrupt. The
tables are those of the host model at 13,000 steps/s in ticks of 1 us (the toolhead's timer counts
at 1 MHz in this mode, because the estimate is in us). Three runs follow once the estimate is
locked: the constant rate, pressure advance and ripple. PD0 is not touched, the driver stays
disabled, no motor. The skew is the distance between marker k and step 100 k.

Second capture, the toolhead running throughout (the main board alone reset):

| Run              | Steps  | Offset mean | Peak to peak | Largest distance from the mean | Interrupt duty |
| ---------------- | ------ | ----------- | ------------ | ------------------------------ | -------------- |
| Constant         | 39,000 | -0.39 us    | 9.6 us       | 5.5 us                         | 4.7%           |
| Pressure advance | 55,510 | +0.58 us    | 11.5 us      | 6.4 us                         | 3.6%           |
| Ripple           | 25,999 | -2.69 us    | 5.8 us       | 3.7 us                         | 4.8%           |

- Every run has the table's step count and its 390, 555 and 259 markers (1,204 in all) against
  the table's: no step late (`late` 0), no frame dropped from the receive queue, no frame refused
  by the main board's driver (`rej_full` 0), `tec` and `rec` 0, no bus-off, both nodes ACTIVE. The offset
  has no trend along a run (+0.1 us/s at most).
- The variable part of the skew is at most 6.4 us, against 100 us proposed by criterion 3. The
  fixed part, the mean of each run, is -2.7 to +0.6 us. Both include the resolution of the capture
  (0.125 us) and the latencies of the two edges.
- The load on the bus is the frames of the tables: the ripple, the heaviest, has 620 frames in 2 s,
  310 frames/s, and with the 20 frames/s of SYNC and FOLLOW_UP it is about 4.7% of the 7,009
  frames/s of the saturation run of L1, against 50% proposed. The figure is computed from the
  tables and the console, not read on the analyser.
- The duty of the step interrupt, 3.6% to 4.8%, is the same as without CAN. D2 covers the TIM2
  interrupt only: the cost of the FDCAN receive interrupt is not in it.

First capture, which gives the cold start: the EBB42 was reset 15 s after the main board, in the
middle of its warm-up. The estimator of the toolhead started over (pairs 129 to 11, its skew
estimate through -281 ppm to +24 ppm in 8 s), while the main board, whose last status had said
`locked` at 15 s, began the first run; the reading is that it started from that stale flag. Run 1
(constant) was played during the
convergence: offset +89 to -42 us, 83 us at most from its mean, still under 100 us but not by
much. Runs 2 and 3 of that capture, after the estimate had converged, agree with the second
capture (largest distance from the mean 6.6 us and 2.7 us).

Limits:

- The queue of the toolhead (32 segments) was full at some point (`ring_max` 32) with the main
  board 60 ms ahead; nothing was lost, but there is no margin. Neither value was measured to be
  chosen.
- The main board must know that the estimate is locked now, not that a status said so earlier: a
  stale status let a run start before the estimate had converged.
- Not measured: option B on the bench; the cost of the FDCAN receive interrupt alone; the heartbeat
  and the 20 ms stop of L4 with a segment queue; a loss of frames during a run; a longer run than
  the 11 s of the three tables; 73 spurious pulses of 20 us or more on D0 outside the runs, cause
  not investigated.

### L3a: stop on loss, heartbeat and the FDCAN interrupt (question 3, option A; criterion 4)

Measured on 2026-11-20 with `main_l3a` and `toolhead_l3a` (`75f3ea2`, busy pin moved to PB9 in
`dd94889`), one capture of 90 s at 8 MHz and the console of the main board. Added to the
previous experiment:

- **Stop on loss.** While a run is on, every frame of the step stream (anchor, segment, heartbeat)
  moves a deadline of `L4_TIMEOUT_MS` (20 ms) ahead on compare 3 of TIM2. If it expires the
  toolhead stops pulsing, throws its queue away and ignores the stream until a RESUME, as in L4;
  the end-of-run anchor takes the deadline off. The deadline is moved by one store to `CCR3`, and
  no read-modify-write of `DIER` is made from the FDCAN interrupt, which the step interrupt could
  undo in the middle (the end of a pulse would be lost).
- **Heartbeat and RESUME.** The main board sends a RESUME at the start of each run and a heartbeat
  every 5 ms until its last frame is out.
- **Ready check.** A run starts only when the toolhead reports a locked estimate with at least 16
  pairs in a status less than 1.5 s old.
- **Five runs:** the constant rate, pressure advance, ripple, pressure advance with a loss (the
  main board stops sending at 2.0 s into the run and holds GPIO 2 high from the transmit-done of
  its last frame, a heartbeat, for 1 s; SYNC and FOLLOW_UP go on) and pressure advance again after
  a RESUME.
- **D3 on PB9** is high while the FDCAN interrupt runs. PB9 is reported accessible; it is not in
  `hardware.md`.

Loss run: 20,229 of 55,510 steps played. The last step came 19.968 ms after the stop marker; 208
steps came after it (the first 0.071 ms after the marker, no gap longer than 0.097 ms). The console
reports `stops` 1, `resumes` 1 and 3,891 steps discarded, thrown away from the queue and never
played. As in L4, the limit proposed for criterion 4 is the timeout itself, so the result is
decided by microseconds: the last step is before the stop, which comes 20 ms after the last frame
received, and it is 0.03 ms inside the limit.

The run after the RESUME has all 55,510 steps and its 555 markers, with the largest distance from
the mean at 6.0 us: no step of the interrupted run came back. The three runs before the loss had
no stop (`stops` 0 until the fourth): the heartbeat kept the deadline from expiring in the
constant run, whose 20 frames are 150 ms apart.

| Run                       | Offset mean | Largest distance from the mean | Step interrupt | FDCAN interrupt, share of the CPU | FDCAN interrupt, entries per second | FDCAN interrupt, mean and longest |
| ------------------------- | ----------- | ------------------------------ | -------------- | --------------------------------- | ----------------------------------- | --------------------------------- |
| Constant                  | 0.00 us     | 5.0 us                         | 5.3%           | 0.23%                             | 211                                 | 10.9 us, 19.8 us                  |
| Pressure advance          | +0.63 us    | 6.5 us                         | 4.1%           | 0.27%                             | 246                                 | 11.1 us, 22.1 us                  |
| Ripple                    | -2.37 us    | 3.1 us                         | 5.4%           | 0.67%                             | 515                                 | 13.1 us, 20.4 us                  |
| Pressure advance, resumed | +0.50 us    | 6.0 us                         | 4.1%           | 0.27%                             | 246                                 | 11.1 us, 20.3 us                  |

- The skew agrees with the previous experiment (at most 6.5 us from the mean) with the receive
  path, the heartbeat and the deadline in the same toolhead. The step interrupt costs 0.5 to 0.6
  points more than without the deadline (4.7%, 3.6% and 4.8% before), likely the check of the
  deadline in the same interrupt; not investigated.
- The FDCAN interrupt takes 11 to 13 us an entry and up to 22 us, 0.2% to 0.7% of the CPU, so the
  whole receive and step path is about 5% to 6%. The step interrupt has the higher priority and is
  not delayed by it; the SYNC timestamp can be.
- The heartbeat adds 200 frames/s: with the 310 frames/s of the ripple and 20 of SYNC and
  FOLLOW_UP the heaviest case is about 530 frames/s, 7.6% of the 7,009 frames/s of the
  saturation run of L1, against 50% proposed. The figure is computed from the tables and the
  frame counts, not read on the analyser.
- `late` 0, no frame dropped from the receive queue, `rej_full` 0, `tec` and `rec` 0, no bus-off.
  The estimate had not locked 27 s after the start; the main board waited ("waiting for a locked
  estimate and a fresh status") and run 1, whose time zero is at 28.6 s, had no cold-start drift.

Limits:

- The loss is the main board ceasing to send the stream, not a pulled cable or a restart of the
  main board, and the SYNC frames kept coming.
- The queue of the toolhead was full again (`ring_max` 32) and held 3,891 steps, about 0.3 s of
  movement, when it was cut: the deadline bounds the time the toolhead goes on after the link is
  lost, not how much is queued at that moment.
- The interrupt widths include two stores of each busy pin; 74 spurious pulses of 20 us or more on
  D0 outside the runs, cause not investigated; the run is shorter than a print.

### L3a: loss by a pulled cable and by a restart of the main board (question 3, option A; criterion 4)

Measured on 2026-11-20 with `main_l3a_pull` (`fc34209`) and `toolhead_l3a` with the status LED
lit during a run (`39395dc`), one capture of 120 s at 8 MHz and the console of the main board. The
main board plays eight runs of pressure advance, each with its own RESUME and a heartbeat every
5 ms, and the toolhead is not reset after the capture begins. A person pulled the wires of the
CAN cable while the LED showed a run: CAN_H first, then CAN_L, then both. The LED went off at
each pull. D3 (PB9) is high while the FDCAN interrupt runs, so the last pulse before a silence
marks the last frame the toolhead received.

Four cuts of the link, from D3 and D1 (PB4, the STEP mirror):

| Cut                                    | Silence of the link | Last step after the last frame received | Steps after it | Steps thrown away, running total |
| -------------------------------------- | ------------------- | --------------------------------------- | -------------- | -------------------------------- |
| Restart of the main board (not a pull) | 0.207 s             | 19.949 ms                               | 208            | 3,665                            |
| CAN_H pulled                           | 2.984 s             | 19.953 ms                               | 208            | 4,743                            |
| CAN_L pulled                           | 0.701 s             | 19.953 ms                               | 208            | 6,796                            |
| CAN_H and CAN_L pulled                 | 3.131 s             | 19.957 ms                               | 208            | 8,160                            |

- Criterion 4 (stop within 20 ms of the last frame): met in all four, 0.04 to 0.05 ms inside the
  limit, with 0.008 ms between the extremes. As in L4 the proposed limit is the timeout itself, so
  the last step is bound to be before the stop, which comes 20 ms after the last frame received.
- The first cut is the restart of the main board by the capture script, which began while a run
  was playing: a restart during a run, not a pull. The silences are those the analyser measured;
  the second pull lasted 0.7 s, shorter than the 3 s asked for, and what the person did is not
  remembered (a contact that came and went is possible: the FDCAN interrupt shows frames at
  irregular intervals of 83 to 124 ms for 2 s after it).
- No step of an interrupted run was played after the stop: the step count of the toolhead on the
  console stood still while it was stopped (193,413 at 41 s and at 43 s of the console), and no
  real step lies between a cut and the start of the next run, with the link back or not.
- Recovery: after each cut the RESUME of the next run cleared the stop (`stops` 4 and `resumes` 4 at
  the end) and the run played from its first step. The first complete run after the last pull has
  all 55,510 steps and its 555 markers, with the largest distance from the mean at 6.4 us; the
  five complete runs of the capture are at 5.8 to 6.7 us. The two runs that began right after a
  cut were cut again by the next pull (34,352 and 39,136 steps), so their skew was not measured.
- The main board refused 10,433 frames for a full driver queue during the cuts (no ACK), went
  error-passive (`tec` 128) at the first pull and was ACTIVE again at the end; no bus-off. While
  the link was down the toolhead ignored what the main board's driver still sent and what came
  after it, until the next RESUME.
- 53 edges on D1 closer than 20 us to the one before (groups of 113 and 8 edges as the wires were
  reseated) are not steps: the shortest interval of any table is 76 us and the step count of the
  toolhead did not change. Probably noise from handling the cable; `analyze_l3a.py` drops them.
  The `late` 1 and `anchors_dropped` 1 of the console were already there when the capture began,
  from an earlier reset of the toolhead in the middle of the main board's sequence.

Limits: four cuts, three of them pulls, with the stop measured on the analyser at 8 MHz
(0.125 us); the person's account of the order and the LED is by eye, not timed; the runs are
shorter than a print; the segment queue (32) was full when cut and 8,160 steps in all were
discarded across the four cuts, about 0.6 s of movement. The cable-pull variant of L4 itself, with
its own images, was not run.

### Decision on the extruder step delivery (#19)

It was decided on 2026-11-20 that option A, timestamped segments over CAN, is the way the
extruder's steps reach the toolhead, and that the L3 spike is closed with it. Option B, rate
updates, was modelled on the host and not run on the bench. The reasons are in
[ADR 0006](../adr/0006-extruder-step-delivery.md), accepted with this decision: A met the four
criteria of the issue on the bench (the link with none lost, the offset between the boards within
4.75 us, the skew of the extruder steps at most 6.7 us from the plan against 100 us, the bus at
about 7.6% against 50%, and the stop 19.95 ms after the last frame, as in L4 decided by
microseconds), and the model gave B the same skew only with updates every 1 ms, at about twice the
bus load.

- Pressure advance runs on the main board, because the steps it sends already include it; the
  question left by the motion spike, where that function runs, is answered. The shape of
  `motion::IExtrusionSink` is not designed here.
- The design is in the new [extrusion](../architecture/extrusion.md); [time](../architecture/time.md)
  carries the offset, jitter and skew measured in this spike.
- Left open: the criterion 4 restated as the timeout plus one step pulse period (not decided); a run
  of ten minutes, the queue depth against the lead and a bound on a segment's duration (#65); the pulse
  made by the timer in hardware (#66); the tick of 0.5 us end to end (#67); #50 and #51 stay open.

### Bugs and constraints found in the link spike

- The L4 script latched the toolhead by waiting longer than its timeout after a RESUME
  (`da6464b`).
- `analyze_clock.py --mode loss` takes every D0 edge for a cycle (see above); the stop latencies
  above were read with a script that keeps only D0 highs longer than 100 ms.
- sigrok leaves a burst of spurious transitions in the last microseconds of a capture; the
  blink check ignores edges in the last 0.1 ms.
- Not exercised by any run, and still open: the transmit counters after a bus-off recovery
  (#51) and the outlier bound of #50.

## Motion architecture: generator window (#63)

Host test (`spikes/motion-architecture`, question H, `SPIKE_TESTS=H`), run on 2026-11-14. The
shortest block the machine can plan (1 step per axis, collinear, feed 1000 mm/s so that the rate
limit of 40,000 steps/s per axis binds) is queued continuously while the ring drains, for 2,500
buffers (1.28 s). Per run: the most parts held in the window after the load step of a fill, the
fills that found the window full with blocks waiting (overflows), the ticks the timeline was
behind the buffer when the window ran empty with blocks waiting (stall), late steps, spacing
violations, and the decoded step count against the planned one.

| Window | Accel 5,000 mm/s^2    | 20,000 mm/s^2      | 100,000 mm/s^2 (reaches 40,000 steps/s) |
| ------ | --------------------- | ------------------ | --------------------------------------- |
| 4      | stall 564 ms          | stall 928 ms       | stall 1,040 ms                          |
| 8      | needs 9: stall 0.3 ms | stall 555 ms       | stall 791 ms                            |
| 16     | needs 9, no stall     | needs 15, no stall | overflow, stall 270 ms                  |
| 20     | no stall              | no stall           | overflow, stall 20 ms                   |
| 22     | no stall              | no stall           | needs 22, no stall                      |

(One axis; three axes need fewer parts: 7, 12 and 22.)

- In every run, every step is emitted, none late, none closer than the pulse spacing, and the
  decoded position equals the planned one. A window that is too small does not drop or misplace
  steps: the timeline falls behind the stream, so the motion is delayed (the stall) and the
  speed profile of the plan is not followed. On a machine that is a stutter in the move.
- The parts needed grow with the acceleration, because a block with a given number of steps
  lasts less the faster the path runs: 9 at 5,000 mm/s^2 (the design value), 15 at 20,000 and 22
  at the rate limit.
- 16 is enough at 5,000 mm/s^2 with a margin of 7 parts, and up to 20,000 with a margin of 1.
  22 is the smallest window with no overflow at the rate limit; it would set
  `Planner::MAX_DEPTH` to 234. It was not decided to change the constant; `WINDOW_PARTS` stays
  16.
- Not covered: blocks with more than one part each (`max_block_mm` splitting) and the cost of
  a larger window in RAM on the ESP32-S3.

## Motion architecture: incremental planner and block-boundary pause (#20)

Host tests (`spikes/motion-architecture`, questions F and B), run on 2026-11-17. Both close
open points of the evidence for decision 1 (pause semantics) and of the planner cost.

### Incremental planner

`Planner::recalculateTail` (flag `PlannerConfig::incremental`) stops the backward pass at the
first block whose entry speed is already at the lower of its junction limit and what the block
before it can accelerate to, and starts the forward pass after it. An append only raises entry
speeds, so such a block and every block before it cannot change. Checked against the full
recalculation on 20,000 random adds and pops (70% of 0.1 mm moves, 5% reversals, 10% turns, feed
changes) at depths 8, 64 and 240: 3,138,821 entry speeds, all equal bit for bit. Visits per
added block (backward plus forward), steady state, one block popped per block added:

| Case                                  | Depth | Full  | Incremental |
| ------------------------------------- | ----- | ----- | ----------- |
| 0.1 mm collinear blocks, feed 500     | 8     | 14.0  | 14.0        |
| 0.1 mm collinear blocks, feed 500     | 64    | 126.0 | 126.0       |
| 0.1 mm collinear blocks, feed 500     | 240   | 478.0 | 478.0       |
| Random moves with reversals and turns | 8     | 9.2   | 3.8         |
| Random moves with reversals and turns | 64    | 116.4 | 5.0         |
| Random moves with reversals and turns | 240   | 431.8 | 5.0         |

- **The collinear case does not improve.** The whole queue is limited by the reach from its
  end, so every entry speed rises with every added block and no exact method can skip a visit.
  The 85% of a core at 80 cycles per visit (assumed, not measured) is unchanged.
- **Where junctions cap the speed the walk stops after about 5 blocks.** The mix above has a
  reversal or a turn every 7 blocks on average, which is more than a typical path has.
- Recalculating every K adds is measured below; a smaller depth together with the generator
  window (#63) was not.
- Not covered: the cost in cycles on the ESP32-S3.

### Passes on every Kth add

`PlannerConfig::recalc_every`: the passes run on every Kth add and the entry speeds in between
stay valid but conservative (a new block enters at zero until the next pass). 0.1 mm collinear
blocks at feed 500, one block popped per block added; the full and the incremental passes give
equal entry speeds at every K.

| Depth | K   | Speed reached | Visits per added block | Share of one core at 80 cycles per visit |
| ----- | --- | ------------- | ---------------------- | ---------------------------------------- |
| 240   | 1   | 488.9 mm/s    | 477.5                  | 79.6%                                    |
| 240   | 4   | 486.8 mm/s    | 119.5                  | 19.9%                                    |
| 240   | 16  | 478.5 mm/s    | 29.6                   | 4.9%                                     |
| 240   | 32  | 468.0 mm/s    | 14.8                   | 2.5%                                     |
| 64    | 1   | 251.0 mm/s    | 125.9                  | 21.0%                                    |
| 64    | 16  | 230.2 mm/s    | 7.8                    | 1.3%                                     |

- At depth 240 the visits fall in proportion to K and the speed reached falls by 2% at K = 16
  and 4% at K = 32. The cycles per visit are assumed, not measured.
- Not decided: the value of K, or whether the load criterion of #12 admits the depth.

### Block-boundary pause

`ModelConfig::pause_at_boundary`: the pause stops at the end of the first block, the rest of the
part in progress counting as one, that is at least the stop distance `v^2 / 2a` away, braking at
the constant rate that ends there at zero (never above `a`). 100 pause points on the composite
path at 150 mm/s and 5,000 mm/s^2, 99 of them in motion:

| Pause                                | Request to last step, maximum | Mean     | Stops not on a block end |
| ------------------------------------ | ----------------------------- | -------- | ------------------------ |
| Decelerate at once, 5,000 mm/s^2     | 62.3 ms, 7.2 mm               | 59.3 ms  | not applicable           |
| Decelerate at once, 2,500 mm/s^2     | 92.3 ms, 9.4 mm               | 86.9 ms  | not applicable           |
| Block boundary, at most 5,000 mm/s^2 | 2,433.7 ms, 58.6 mm           | 371.3 ms | 0 of 99                  |

- Every stop is on the end of a block of the original path and the resumed run has the step
  count and final position of the uninterrupted one, no late step and no spacing violation.
- The time and distance follow the length of the block: the worst case is a block of about
  54 mm, braked over its whole length at an average of about 22 mm/s. The cost is bounded only
  if the block length is.
- With the moves split by `max_block_mm` (the stop is checked against the ends of the split
  blocks, 0 of 99 off a block end in both runs):

| Blocks split at | Request to last step, maximum | Mean     |
| --------------- | ----------------------------- | -------- |
| not split       | 2,433.7 ms, 58.6 mm           | 371.3 ms |
| 10 mm           | 510.3 ms, 17.1 mm             | 134.1 ms |
| 2 mm            | 133.6 ms, 9.1 mm              | 77.5 ms  |

- At 2 mm the pause is close to deceleration at once (62.3 ms, 7.2 mm) and always on a block
  end; the cost is one block per 2 mm of path in the planner.
- Not built: a pause in the middle of an abort.

### Decision on the pause

It was decided on 2026-11-17 that:

1. **A pause stops in the middle of a block**: the deceleration starts at the end of the
   committed ring and the rest of the block is held for the resume. The block-boundary pause
   is not adopted; the generator keeps it as an option until the planner cost of short blocks
   is measured on the ESP32-S3.
2. **The deceleration is a machine parameter (`pause_decel`) with a default of 5,000 mm/s^2**,
   the acceleration of the planner. The mechanical effect of other values was not measured.

3. **Provisional: the tick is a 64-bit absolute count with 32-bit relative durations (#33).**
   It was decided on the same date that it is confirmed or replaced (a 32-bit tick with a
   wrap-safe comparison is the alternative) once the cost of 32 and 64-bit addition and
   comparison is measured on both boards. The absolute
   tick and the start of a block are integer and 64 bits wide, so no wrap exists inside a print
   (a 32-bit tick at 2 MHz wraps after 35.8 min). Anything relative to the start of a block may
   be 32-bit or float, provided a block is short in time (a cap on block length, measured at
   0.44 tick for 5 mm). Absolute times and durations are distinct types. The cost of 64-bit
   arithmetic on the STM32G0 and the cycles on the ESP32-S3 are not measured.

Not decided in #33: the unit of the tick (2 MHz fixed or the step clock period), one tick per
board or a shared one, and the correction of drift between the boards' crystals (#19).

The structure of `motion` is not decided as a whole: the integer or float fill is open.

### Decision on the extrusion sink

It was decided on 2026-11-21 that `motion::IExtrusionSink` takes a batch of absolute step times
with pressure advance applied, so that `motion` knows neither the wire format nor the unit of a
segment, and that the encoder from step times to segments is a pure function in `proto`. Two
alternatives were set aside: one call for each step (13,000 virtual calls a second through a seam)
and segments produced by `motion` (the 16.12 format and the 5 us tolerance would sit in `motion`,
and the unit of the tick, open in #33, would be fixed there). The design is in
[extrusion](../architecture/extrusion.md) §5. Not measured: the cost of the encoder on the ESP32-S3.

### Decision on homing and probing

It was decided on 2026-11-21 that:

1. **Homing is in two passes**: a fast approach, a retract, and a slow approach. The reference is
   the position of the slow pass. The speeds and the retract distance are values of each axis in
   the machine configuration, with a cap on the fast speed. The layer of the sequence is not
   decided.
2. **The stream stops on a trigger by the same abort as the e-stop, in both passes.** The trigger
   interrupt is IRAM-safe, the overshoot is 1 step (0.0125 mm) at 10, 25 and 50 mm/s (host, 100 us
   of latency), and the position is the count of steps of the stream, recoverable to within one step
   on the board (#12, experiment 4 part C). The cost is a stop without deceleration, whose
   mechanical effect was not measured.
3. **The window with deceleration is kept as an option** until the dead stop is tried on the
   bench: 3 buffers (1.54 ms) held for 30 s under network load with the count exact, 2 and 1 not
   (the README of the spike, "Homing window"); an overshoot of 0.13 to 0.36 mm at 50 mm/s
   estimated from the host sweep.
4. **There is no sensorless homing.** The end stops are mechanical switches
   ([scope](../architecture/scope.md) §1), which closes the DIAG case of point 4 of #32.

Not decided in #32: the constant D that turns the descriptor into a position (fitted, not fixed),
the trigger latency of a GPIO interrupt on X_MIN, Y_MIN and Z_MIN, the probe repeatability on Z
(point 5), the latency of a probe on the toolhead over CAN (point 6), the cap on the fast speed,
and the mechanical effect of the dead stop. The constant D and the latency of the GPIO interrupt of X_MIN are
measured in the next section.

### Homing trigger on the bench (2026-11-22)

Image `exp4_homing` of `spikes/step-generation` (part D of experiment 4), main board, no motors, drivers disabled.
The abort of #12 (stop order force-first) is requested by the **GPIO interrupt of X_MIN (GPIO 11)**, as a homing
trigger would: the GPIO interrupt service is allocated IRAM-safe (`CONFIG_GPIO_ISR_IRAM_SAFE`) and its handler, in
IRAM, calls `abortNow`. The marker pad (GPIO 2) is wired to GPIO 11 with a jumper; a GPTimer alarm at a random time 30
to 150 ms into the move raises the pad, so the trigger edge is an output edge of the board and not a switch. 25
repetitions at 800, 2,000 and 4,000 steps/s (10, 25 and 50 mm/s at 80 steps/mm, the speeds of the decision) and at
40,000 steps/s, the stream on three axes. The latencies are from the CPU cycle counter, from the write of the edge to
the entry of the abort (`trigger to abort start`) and to the STEP pads forced low (`trigger to stopped`).

| Steps/s | Trigger edge to abort start, min / mean / max | Trigger edge to STEP forced low, min / mean / max |
| ------- | --------------------------------------------- | ------------------------------------------------- |
| 800     | 2.00 / 2.00 / 2.00 us                         | 5.51 / 5.57 / 5.61 us                             |
| 2,000   | 2.00 / 2.00 / 2.00 us                         | 5.51 / 5.58 / 5.61 us                             |
| 4,000   | 2.00 / 2.24 / 7.42 us                         | 5.51 / 5.83 / 11.02 us                            |
| 40,000  | 2.00 / 2.05 / 2.35 us                         | 5.51 / 5.67 / 6.18 us                             |

- **The analyser agreed.** In a second run of the 100 stops, with 78 of them inside a 28 s capture at 12 MHz (D0 the
  trigger edge, D5 to D7 STEP X, Y and Z), the last STEP edge after the trigger was at most 3.67 us after it (one
  trigger; none after the others within 500 us), and one pulse began after the trigger edge. Pulses cut short by the
  forced low: 4 of the 100 in the first run (1 at 4,000 steps/s, 3 at 40,000), the known effect of #54.
- **The overshoot of the stop itself is below one step at every speed measured.** The worst trigger to stopped is
  11.0 us, which is 0.04 step at 4,000 steps/s and 0.44 step at 40,000; the decision assumed 100 us of latency on the host.
  The one slow case (7.42 us to start, 11.02 us to stop, at 4,000 steps/s) was not explained.
- **Position recovered from the descriptor, against PCNT** (the first 12 repetitions of each speed fit the constant,
  the other 13 are held out; the model that reads the descriptor and subtracts D):

  | Steps/s | Held out, exact on all three axes | Within one step | D that fits the first 12 |
  | ------- | --------------------------------- | --------------- | ------------------------ |
  | 800     | 13 of 13                          | 13 of 13        | 192 to 288 B             |
  | 2,000   | 11 of 13                          | 13 of 13        | 192 to 448 B             |
  | 4,000   | 12 of 13                          | 13 of 13        | 200 to 304 B             |
  | 40,000  | 7 of 13                           | 13 of 13        | 234 to 270 B             |

  **One constant fits all four speeds**: the ranges meet at 234 to 270 B (117 to 135 us), so D of about 250 B (125 us)
  turns the descriptor into a position to within one step. The model that also subtracts the FIFO count of the GDMA
  gives the same totals with D from 193 to 223 B. In the first run all 100 restarts after a stop counted the commanded
  steps (PCNT equal) with no descriptor error and no late pulse.
- **Not covered:** Y_MIN and Z_MIN (the same service on other pins, not run), a real switch (bounce, the conditioning of
  the line, 3.3 V logic), the trigger with the network or a flash operation running, a probe on Z and its repeatability,
  a probe on the toolhead over CAN, the mechanical effect of the stop without deceleration (no motors) and the cap
  on the fast speed. The run is one of 100 stops.

### Shapers of two and three impulses

`ImpulseShaper` (up to 3 impulses) with ZV, MZV (span 0.75 of the damped period) and EI (5%
vibration tolerance) from their usual definitions, for an assumed resonance of 50 Hz and damping
0.1 (the machine's are not measured; the definitions were not checked against a vibrating
system, the number and spacing of the impulses are what is used). Axis X, same paths as the
stand-in. In every run the step count equals the unshaped one, the order is monotone, the end
position is exact and no step is closer than the pulse spacing.

| Shaper | Impulses | Extra lookahead        | Position evaluations per step  |
| ------ | -------- | ---------------------- | ------------------------------ |
| ZV     | 2        | 10.1 ms (19.6 buffers) | 22.1 (4 blocks), 19.2 (0.1 mm) |
| MZV    | 3        | 15.1 ms (29.4 buffers) | 33.2, 28.8                     |
| EI     | 3        | 20.1 ms (39.3 buffers) | 33.3, 28.8                     |

- The cost grows with the number of impulses (about 11 evaluations per impulse and step with
  the bisection of the stand-in) and the lookahead with the span of the last one.
- Not covered: the effect on vibration, shaper delay at the resonances of the real machine, the
  cost in cycles on the ESP32-S3.

## Moonraker subset (#27)

Status: the host part (2026-11-21) and the API on the board beside the step stream (2026-11-22) are measured;
criteria 1, 2 and 3 are met. The files of Mainsail were served from a flash partition on 2026-11-22 and it was decided
to keep them there ([ADR 0011](../adr/0011-web-interface-files.md), accepted). The CPU of the API and a print
through the interface are not measured.

### Host part

Mainsail v2.19.0 was run in Chrome on 2026-11-21 against a mock of a Moonraker subset
(`spikes/moonraker-subset`, host only).

- **Pass criterion 1 on the host:** Mainsail connects, shows the temperatures, the position and the
  files, and sends a console command, against a mock that answers 17 methods of connection and
  state and `printer.gcode.script`. The three axes at R are not part of the host run.
- **Size of the client (question 2):** 193 files, 9.97 MB raw and 3.10 MB with each file gzipped.
  Where it lives (a flash partition beside the OTA slots, or the SD card) is not decided.
- **Used and possible:** 17 methods and 2 HTTP paths for the connection and the daily use; the
  client's code names 73 methods and 18 paths, most of them for features that an adapter can omit
  (updates, services, timelapse, spoolman, device power).
- **Found by running it:** the temperature panel needs a `heaters` object; a file in a directory is
  `filename`, not `path`; the console text arrives as a `notify_gcode_response` notification and not
  as the result of the call; a heater target is sent as the Klipper command
  `SET_HEATER_TEMPERATURE`, which the adapter translates; and the client sends JSON-RPC batches.
- **The internal state the objects need** is in the README of the spike.
- **Not measured on the host:** printing, pausing, the upload, the download and the emergency stop through the
  interface. The cost on the board is in the next section.

### On the board (2026-11-22)

Image `exp3_moonraker` of `spikes/step-generation` (plan 12 of experiment 3), main board, no motors, drivers
disabled, the board as a WiFi station with power save off, an optimised build
(`CONFIG_COMPILER_OPTIMIZATION_PERF`) and the task watchdog on the idle tasks of both cores with panic. One
stream of 900 s at 40,000 steps/s on three axes, fill in the GDMA interrupt on core 1. The API runs in the
HTTP server of the IDF on core 0 (`moonraker.cpp`): `/websocket` and a catch-all 404 with CORS. Mainsail v2.19.0
is served by the PC (the board is the only entry of `instances` in its `config.json`), so the board answers the
API only; the storage of the files (question 2) is not measured here. The answers are those of the mock, generated
by `tools/gen_board_data.py` (21 fixed answers, the status of the 14 objects at 1,864 bytes, the file list, the
metadata and the database items), plus `printer.objects.query` and `subscribe`, a console script (its text goes
back as `notify_gcode_response`), and `notify_status_update` once a second to each subscribed client. The
requests are read in place with no JSON library (ESP-IDF 6.0.1 no longer ships cJSON), so the RAM and the time of
a request are a lower bound for a library.

- **Criterion 1: met, as seen in Chrome by the owner of the bench.** With the three axes stepping Mainsail
  connected, showed the temperatures and the position changing, accepted a console command (`G28`, answered
  "command accepted") and listed `test.gcode`. The tool that drives the browser could not load the page (an error
  page on the loopback and on the PC's address), so this is the observation of a person and there is no
  screenshot. Printing, pausing, the upload, the download and the emergency stop were not exercised.
- **Criterion 2: met.** The step stream was exact with clients connected, and the RAM per client is far
  below the limit:

  | Item                                          | Result                                                  |
  | --------------------------------------------- | ------------------------------------------------------- |
  | PCNT against the command                      | 36,000,000 on X, Y and Z, equal                         |
  | Descriptor errors, late pulses                | 0, 0                                                    |
  | Lookahead floor                               | 63 of 64 (32.3 ms)                                      |
  | Gap between fill interrupts                   | 502.3 to 521.7 us (nominal 512.0)                       |
  | Fill interrupt, mean / maximum                | 44.2 / 47.9 us; core 1 8.6% while stepping             |
  | Internal RAM free after boot, no client       | 170,311 B (largest block 96,256 B)                      |
  | With 2 websockets                             | 168,315 to 168,543 B                                    |
  | With 6 websockets (5 subscribed)              | 167,151 B steady, 3,160 B below no client               |
  | Lowest, while pages load                      | 126,967 B (43,344 B below no client)                    |
  | Dips while clients poll                       | to 151,067 and 151,491 B for 5 to 10 s, then back       |
  | All clients closed                            | 169,967 B, largest block 96,256 B                       |
  | Requests, notifications pushed                | 153 requests, 3,696 status pushes                       |
  | Unknown methods, send errors, bad JSON        | 0, 0, 0                                                 |
  | Longest request                               | 8,077 us                                                |

  The criterion was at most 32 KB per client with 3 clients. The steady cost of 6 websockets is about 0.5 KB
  each, and the worst moment, with up to 6 websockets and pages loading together, took 43 KB in all. The sockets
  and buffers of the network stack are allocated at boot and are not in this figure, so it is the cost above the
  stack and it depends on the limit of open sockets (8, with the oldest one purged when it is reached). The RAM
  came back to the value with no client, so no leak was seen in 15 minutes.
- **The count of websockets was not understood.** It stayed at 2 with 3 tabs open and rose to 6 with a fourth,
  one tab having no connection (the page said to add the printers to `config.json`). Whether a tab opens more than
  one connection or the browser held the others back was not determined, so the count is reported as
  websockets, not as tabs. The figures are from this run of 900 s; an earlier run of the same image was lost
  when the serial logger was closed, which resets the board.
- **Found by running it:** with `instancesDB` set to `json`, Mainsail reads only `instances` and ignores the
  host and port above it; its `config.json` has to be served with no caching, as the browser kept the old one; the
  handshake of Mainsail needs a request header limit above the 512 bytes of the default
  (`CONFIG_HTTPD_MAX_REQ_HDR_LEN`).
- **Criterion 3:** the endpoints and objects used are listed in the host part and are the ones the board answers.
- **Not measured:** the CPU of the API (the build has no run-time statistics, so core 0 idle was not read), the
  cost of a JSON library, subscriptions that name fields, a print through the interface, the assets served by the
  board (flash partition or SD card), more than 6 websockets (the server purges the oldest at 8 sockets), and a
  second run.

### The files of the interface (2026-11-22)

The same image, `exp3_moonraker`, with a partition table that adds a `www` partition of 4 MB at 0x120000
(`partitions_exp3_www.csv`; `factory` stays at 0x10000 with 1 MB). The Mainsail release is packed by
`tools/pack_www.py`: each of the 193 files gzipped on its own (9,965,673 bytes raw, 3,094,627 gzipped), an index of
128-byte entries (path, content type, offset, size, raw size, CRC-32) and the data, 3,119,631 bytes in all, 74% of
the partition. It was written with `esptool` in 20.0 s (hash verified), with the machine stopped. The board maps the
partition (`esp_partition_mmap`, a read goes through the cache) and answers a path with the gzipped file, with
`Content-Encoding: gzip` and no cache header. `tools/load_www.py` loads the 193 files from the PC the way a browser
does (four persistent connections) and checks the CRC-32 of each answer against the image.

| Item                             | Without the stream              | With three axes at 40,000 steps/s |
| -------------------------------- | ------------------------------- | --------------------------------- |
| 193 files, 3,094,627 B, per load | 4.80 to 5.40 s (3 loads)        | 4.49 to 5.58 s (5 loads)          |
| Rate                             | 559 to 630 KB/s                 | 541 to 673 KB/s                   |
| Files lost or with a wrong CRC   | 0 of 579                        | 0 of 965                          |
| Slowest file                     | 0.6 to 1.2 s (the `index` file) | 0.6 to 1.3 s                      |

- **The step stream was not disturbed.** In the run of 900 s, with these loads and a browser connected: PCNT equal to
  the command on X, Y and Z (36,000,000 each), no descriptor error, no late pulse, lookahead floor 63 of 64
  (32.3 ms), the gap between fill interrupts 494.6 to 529.4 us, the fill interrupt 44.2 us on average and 47.8 us at most
  and 8.6% of core 1, the same figures as the run of the API alone.
- **Mainsail served by the board** (the page at `/index.html` in the browser of the person who runs the bench, a
  hard reload, the stream running): the interface was up in about 1 s and showed what it showed with the API alone.
  There is no screenshot. The root `/` showed a page of `x` characters, which is the load page that experiment 3
  registers at that exact address and which takes precedence over the catch-all of the files; it is a fault of the
  spike and not of the partition.
- **RAM:** 170,175 B of internal RAM free after the network joined; about 150 KB free and 136,023 B at the lowest while
  the four connections of the loader were open; 166,999 B with one websocket; 128,343 B the lowest since boot, while
  the browser loaded the page.
- **The HTTP server of the IDF serves one request at a time.** The longest send was 1.13 s; in that time the other
  requests and the status pushes to the clients wait. The answer time of the API during a page load was not
  measured.
- The board counted 1,565 files and 25.9 MB served and 2 requests for files that are not in the image (the optional
  files Mainsail asks for), answered with a 404.
- **Not measured:** the SD card as the place of the files, a write of the partition over the network and a cut of
  power during it (the interface would be broken, not the API), a cache in the browser (every answer was sent with
  no cache header), a release larger than this one, and the answer time of the API during a load.

## Toolhead footprint and CAN update path (#24)

Status: the size of an existing image was measured on 2026-11-21 and Katapult as the bootloader on
2026-11-22, on the bench toolhead (an EBB42 with its heater disconnected), with the update sent from the main
board over CAN. Questions 1 (size of a skeleton) and 4 (where the configuration lives) are not answered. The
criterion that an interrupted transfer leaves a bootable image is not met by Katapult as built, and is met in the
tested cases when the host writes a launch stub last (the last section). It was decided on 2026-11-22 to adopt Katapult
with that order ([ADR 0010](../adr/0010-toolhead-update.md), accepted).

### The size of an existing image

Measured on 2026-11-21 by building `toolhead_l3a_hotend` of `spikes/can-link` (`ststm32@19.7.0`,
GCC 14.2.1, the framework's default flags, `arm-none-eabi-size`). It is the closest image to a
toolhead that exists: the FDCAN driver, the sync estimator, the receive path and the stop deadline,
the extruder segment player of L3a and the hotend loop beside them. Nothing was flashed.

| Section | Bytes  |
| ------- | ------ |
| `text`  | 19,920 |
| `data`  | 108    |
| `bss`   | 3,336  |

That is about 20 KB of the 128 KB of flash and 3.3 KB of RAM. It is not a skeleton of the image
that the toolhead will carry: it has no assertions, no `proto` module, no configuration page and no
bootloader, and the flags are not those of `conventions.md` §2 checked for `-Os`. The size of
Katapult at the start of the flash, the application offset it forces, and what an interrupted
update leaves behind were not measured and need the board. The questions of #24 on the update path
and on where the configuration lives are open.

### Katapult on the toolhead (2026-11-22)

Katapult was already assumed on the EBB42, so the flash was read first (DFU upload, no write): 131,072 bytes
from 0x08000000, 64 pages of 2 KB. It held no Katapult: the vector table at 0x08000000 was that of the
fail-safe image of the day before (reset handler 0x08001BFD, code ending at 0x1D38), 0xFF up to 0x2000, no vector
table at 0x2000, and stale data of older images up to 0x1042B. Every DFU flash of the spikes writes from
0x08000000 and had overwritten the bootloader. The option bytes were not read, so it is not known whether the
dual-bank mode of the STM32G0B1 is enabled.

**The binary.** A build tree of Katapult exists on the PC (commit `ec59b9b` of 2026-03-20, built on 2026-08-22, the
`Makefile` changed in two lines for symbolic links). Its configuration: STM32G0B1, 64 MHz from an 8 MHz
crystal, bootloader at 0x08000000, **application at 0x08002000** (8 KiB reserved), FDCAN on PB0 and PB1 at
1 Mbit/s, PB13 forced low at start (the heater), double reset enabled, `-Os`, block of 64 bytes.
`katapult.bin` is **3,772 bytes** (46% of the 8 KiB reserved); `canboot.bin` is identical. The flash was
erased with the mass-erase command of the DFU loader and `katapult.bin` written; a read back showed it identical
at 0x08000000 and **no byte other than 0xFF after it** (127,300 of the 131,072 bytes read, 0 different from 0xFF).

**The protocol on the bench.** The host side runs on the main board (`spikes/can-link`, mode 9, 428 lines in
`katapult_main.cpp`): the admin identifiers 0x3F0 and 0x3F1, a node id of 128 (the first one `flashtool.py`
hands out, so the commands go on 0x200 and the replies on 0x201), commands in frames of 8 bytes with the
CRC16 of `flashtool.py`. The bootloader answered the query 0.1 s after it started, with the UUID
`429e349a711a` and the application byte 0x11 (Katapult). `CONNECT` returned protocol 1.1.0, application
address 0x08002000, block of 64 bytes, MCU `stm32g0b1xx` and an empty software version (built with
`KATAPULT_VERSION ""`).

**The application behind it.** The fail-safe image of #26 was linked at 0x08002000 (`app_2000.ld`, a copy of the
framework's script with the flash origin moved and RAM shortened by 8 bytes so that the stack ends at
0x20023FF8, the slot where Katapult reads the request to stay in the bootloader). The image is 7,572 bytes. The
vector table must be moved: the start-up code of the HAL leaves VTOR at 0, so `main` sets it to 0x08002000
before anything is enabled. To enter the bootloader from the running image it writes the request code at the
address in the first word of the bootloader's vector table and resets (`can_driver.cpp`, on the admin frame
with the command 0x02; the UUID that follows is not checked).

| Step (one update of 7,572 bytes)                   | Measured                                                                               |
| -------------------------------------------------- | -------------------------------------------------------------------------------------- |
| Reboot request to the bootloader answering         | about 110 ms                                                                           |
| 119 blocks of 64 bytes, one acknowledgement each   | 422.6 to 444.6 ms (3 runs), 0 retries                                                  |
| Slowest block (block 32, first of the second page) | 25.00 ms in all 3 runs (the page erase)                                                |
| EOF                                                | acknowledged, 4 pages written (3 once, when block 0 was identical to the one in flash) |
| Read back of the 119 blocks and comparison         | 237.9 ms in all 3 runs, 0 differences                                                  |
| `COMPLETE`, then the application's status frames   | back within about 2 s                                                                  |

- The first update after the flash of the main board was not observed (the console was opened later); the three
  rows are from the runs that were.
- Katapult refuses a block below the application address (`flashcmd.c`), so a transfer cannot touch the
  bootloader.

### Interrupted transfers (2026-11-22)

The interruption was made from the host side (the main board stops sending), so it is the state of a transfer
that stopped and not that of a cut at an arbitrary point. "Silent" means that none of the status frames that the
image sends every second arrived; a hang and an image that does not run were not told apart. The new image was
identical to the one in flash, so the incomplete image of the second test has a hole of 4 blocks (256 bytes at
0x2F00 to 0x2FFF, inside `HAL_RCC_OscConfig`, the clock set-up), a milder case than a different image.

- **What the code allows.** `application_check_valid` (`armcm_canboot.c`) accepts the application when its first word
  is neither 0 nor 0xFFFFFFFF, and the first block sent is the one that holds it. On the STM32G0
  (`stm32/flash.c`) the first block of a page erases the page and the other blocks of the page are refused unless
  they are erased, so block 0 cannot be written last. After block 0 any reset starts a partial image.
- **One block, then `COMPLETE`.** The bootloader reset and jumped; the toolhead was silent for the 10 s read, the
  main board's transmit counter rose to 114 (nothing acknowledged its frames). A double reset brought the bootloader
  back (it answered the query at 0.106 s) and a full update restored the application (119 blocks, 0 differences).
- **60 blocks, no `COMPLETE`, then the power of the toolhead cut** (done twice; the second with one action at a
  time, the console running and each line timed):

  | Action                          | What followed                                                     |
  | ------------------------------- | ----------------------------------------------------------------- |
  | Transfer stopped after 60 blocks | the bootloader stayed, CAN alive, `tec` 0                        |
  | USB power cut and restored       | silent for more than 40 s (37 s in the first attempt)           |
  | One reset                        | silent for 25 s                                                   |
  | Double reset                     | no frames for 20 s; the query was answered at 0.106 s            |

  A full update then restored the application. An earlier attempt of the same test showed the application
  running after a double reset, with frames at 0.43 s of the next run; it did not repeat in the second test and is
  not explained (a double tap that missed the window of the bootloader is the likely cause).
- **The criterion is not met as built.** An interrupted transfer after block 0, with a reset or a power cut, leaves
  a toolhead that does not run until a double reset by hand (or DFU). The old image is gone, as the pages are erased
  as they are written. Ways out that were not tried: a bootloader that keeps the old image until the new one is
  complete (two banks), a change to Katapult, or accepting the double reset as the recovery.

### The launch stub, written last (2026-11-22)

Katapult jumps through the first two words at `LAUNCH_APP_ADDRESS` (0x08002000) and takes the application as valid when
the first of them is neither 0 nor 0xFFFFFFFF, and it only refuses a block below that address; it does not ask for any
order (`flashcmd.c`, `armcm_canboot.c`). So the page at 0x08002000 is made a **launch stub**: the first two words of the
real vector table (the initial stack pointer and the reset handler), and the image is linked 2 KB after it, at
0x08002800 (`app_2800.ld`, environment `toolhead_failsafe_app28`). The host erases the stub first, sends the image,
reads it back, writes the stub last and then sends `COMPLETE`. Katapult itself is the binary of the day before,
unchanged. The host side is the same spike (`katapult_main.cpp`, mode 9), with the order above.

| Step (one update of 7,572 bytes)                    | Measured                                        |
| --------------------------------------------------- | ----------------------------------------------- |
| Stub erased (a block of 0xFF at the launch address) | acknowledged; the bootloader has no application |
| 119 blocks of 64 bytes from 0x08002800              | 422.8 to 444.8 ms (3 runs), 0 retries           |
| Read back and comparison of the 119 blocks          | 237.9 ms in every run, 0 differences            |
| Stub written and read back                          | 4.8 to 4.9 ms (SP 0x20023FF8, reset 0x08004459) |
| `COMPLETE`, then the application's status frames    | the frames came back 1.1 s later                |

**Interrupted transfers, with the power of the toolhead cut by hand** (one run of each):

| Where the update stopped                      | What the toolhead did after the power cut            |
| --------------------------------------------- | ---------------------------------------------------- |
| After 60 blocks, stub erased                  | stayed in the bootloader, answered the query at once |
| Image complete and verified, stub not written | stayed in the bootloader, no status frame, answered  |
| Update completed (stub written)               | the application started by itself, counter back to 1 |

The criterion 2 of the issue (an interrupted transfer leaves a bootable image) is met at these points as "the toolhead
stays in the bootloader and the update can be run again"; the old image is gone as soon as the stub is erased, as
pages are erased while they are written. It was not run at 20 random points (the bench has no switchable supply and the
interruptions are from the host), nor with the power cut inside the write of the stub (about 85 us of one double word).

Three behaviours of Katapult that the host has to respect, all measured:

- **`COMPLETE` with no valid stub hangs the toolhead.** It marks a request to start the application and the next reset
  jumps without checking validity (`reset_handler_stage_two`); with the stub erased the jump goes to 0xFFFFFFFF and the
  toolhead sent nothing until its power was cut. The host sends `COMPLETE` only after the stub is written and read back.
- **A host that stops in the middle of a command leaves the bootloader deaf to commands** on its node id until its
  power is cut, in one accidental and one controlled run (5 of the 10 frames of a block, then nothing). The query and the
  node id still work, the next `CONNECT` gets no answer, and 80 bytes of zeros sent to flush the parser did not help
  (they got a NACK from a fresh bootloader and nothing from this one). The likely cause, read in `command.c` and not
  tested, is that the parser looks for the next header byte from the start of the buffer and finds the one of the
  broken command. A reset of the main board during an update lands inside a command about 40% of the time (the 10
  frames of a block take about 1.4 ms of the 3.55 ms that each block takes).
- **A committed image that crashes at start has no way back** except a double reset or DFU: there is no second slot.

A reboot request from the application into the bootloader also works with the application behind the stub: a later run
found the application running, the host asked it to reboot, and the bootloader answered 110 ms later and took the update.

### Not covered by the measurements of #24

- Criterion 3 (the version of the other board checked at the handshake): nothing exists yet.
- Question 4 (where the configuration lives and when it may be written).
- The RAM of Katapult, a realistic image beside it (the 20 KB image of the previous section would use about 28 KB
  of the 128 KB with the 8 KiB of the bootloader) and the option bytes (dual bank).
- A cut at a random moment of the transfer and 20 repetitions (the bench has no switchable supply), a corrupted
  block, and the time of a transfer with the application's CAN traffic on the bus.
- The state of PB13, the heater gate, while a partial image is jumped to or hangs: Katapult drives it low, the chip
  resets its pins at the jump, and whether the board has a pull-down on it is not recorded.
- The effort of the host side in the product: 428 lines on the main board include the throwaway console and the
  variants of the test; the part that talks the protocol is the CRC, the framing and one function per command.
- No ADR and no `update.md`; the choice between Katapult and an own bootloader is not made.

## Flash layout, OTA rollback and resume (#25)

Run on 2026-11-14 (IDF 6.0.1, `spikes/flash-storage`, main board, no motors). Not a power cut: the
cut is a reset of the chip from an IRAM-safe timer, inside a flash erase or write, and the flash
chip keeps its supply, so a torn write from a real loss of power is not reproduced.

Proposed layout for the 16 MB (`partitions.csv`): `nvs` 32 KB, `otadata` 8 KB, `phy_init` 4 KB,
`coredump` 64 KB, `resume` 64 KB, `ota_0` and `ota_1` 3 MB each, `www` 2 MB, 7.75 MB unassigned.
No factory app: the rollback is the second OTA slot. A 1.26 MB test image uses 40% of a slot.

- **OTA with rollback (criterion 1):** the running image (1.26 MB) is copied to the other slot
  and the chip is reset at a random moment. A copy into a blank slot takes 2.65 s, into a slot that
  holds an image 3.2 to 5.3 s (the erase is the long part), and its last 0.28 s are the image
  check and the boot slot write. A first run calibrated on the blank slot cut only the first half
  of the copy and never reached that part; it was repeated calibrated on a used slot. Final run,
  37 trials, 37 passed, the longest silence between boots 5.3 s:
  - 29 cuts between 1.1 s and 5.6 s of the copy, 10 of them aimed at the image check and the
    boot slot write: all 29 booted a valid image, 21 on the old slot and 8 on the new one (cut
    after the boot slot was set), and the new slot was confirmed at that boot.
  - 6 trials booted the new image and made it fail without confirming (3 resets, 3 aborts): all
    6 returned to the old slot and marked the new one `aborted`.
- **Persisted data (criterion 2):** a blob is a header (version, payload size, CRC-32) and the
  payload of that version. A version 1 blob is read by version 2 code and the added fields get
  defaults; a newer version, a flipped bit, a wrong size and version 0 are refused with a status.
  Host test, 10 cases (`host/test_config_blob.cpp`).
- **Resume record (criterion 3):** a 64-byte record in a log of 1,024 slots in the `resume`
  partition, newest valid CRC wins. Cost, with the machine stopped:

  | Operation                            | Median  | p99     | Max     |
  | ------------------------------------ | ------- | ------- | ------- |
  | Record write, 64 B                   | 176 us  | 5.0 ms  | 10.2 ms |
  | Sector erase, 4 KB (1 in 64 records) | 18.7 ms | 26.5 ms | 26.5 ms |
  | NVS blob 64 B and commit             | 2.0 ms  | 41.7 ms | 52.0 ms |
  | Read the whole log at boot           | 10.8 ms |         |         |

  The worst save is an erase and a write, about 37 ms. Both cores are suspended during a flash
  operation (experiment 6), which is why the record is written only while the machine is stopped.
  30 resets at random moments of the write loop: 30 of 30 passed (nothing acknowledged was lost,
  the newest valid record was the last acknowledged one or the one in flight, no torn record).
  21 of the 30 cuts fell in the erase that opens a sector, but the chip completes an erase that
  the reset interrupted, so no torn sector was seen either.
- **Secure boot and flash encryption (question 5), from the ESP-IDF pages for the ESP32-S3:**
  - Flash encryption burns `SPI_BOOT_CRYPT_CNT` and a key block, irreversibly. Development mode
    also burns the download-cache and JTAG disables and allows plaintext reflashing from UART;
    release mode write-protects the counter, disables manual encryption and leaves OTA as the only
    plaintext path. Writes to encrypted partitions are 16-byte aligned and 16-byte sized.
    Bootloader, partition table, `otadata` and apps are encrypted by default; custom data
    partitions only with the `encrypted` flag, and `nvs` needs its own NVS encryption. The page
    does not reconcile whether `DIS_USB_JTAG` is burned in development mode; the bench board
    uses the USB serial/JTAG port as console, so this is to be read on the chip before use.
  - Secure Boot v2 burns `SECURE_BOOT_EN` and key digests, uses RSA-PSS with RSA-3072, allows up
    to three keys and revokes them irreversibly. Every image, including an OTA one, must be signed
    with a key whose digest is in eFuse; a failed OTA app falls back to the other signed one.
    Signature blocks are 4 KB and signed apps are padded to 64 KB. The bootloader grows and
    `idf.py flash` does not reflash it. The page does not discuss rollback protection.
  - Both change the bootloader size, so the partition table offset may have to move. Whether they
    are used is not decided.
- Not covered: a real power cut (so a write torn at the chip), an image different from the
  running one, a resume record while the planner is running, and the
  `storage.md` and ADR of the issue, which wait for a decision.

## Fail-safe (#26)

Status: sessions A (link, e-stop and silence) and B (hang of the main board) measured on 2026-11-22,
one capture per configuration. The criteria of the issue are met for the e-stop across the link and
for the heater cut on silence. They are not met for the outputs after a hang of the main board; the
three findings were decided or deferred on 2026-11-22 (see "Verdict (#26)"). The brown-out and the power-up of the machine
with VM on were not measured.

### Values fixed before measuring

Nothing was measured when these were fixed. On 2026-11-21 the proposed values of the issue were
checked against the repository and these were fixed:

1. **The toolhead cuts its heater when the link has been down for 300 ms**, three SYNC periods of
   100 ms (`HEATER_LINK_TIMEOUT` in `toolhead`). The 20 ms of the extruder stream applies only while a
   run is on; without one the SYNC is the only periodic frame. Criterion 2 is the heater off within
   this timeout of the last frame plus the local cut-off bound of #21, about 10.1 ms.
2. **An e-stop on one board reaches the outputs of the other within 20 ms**, as proposed. A frame
   takes 143 us, so the limit is loose; the measured value is recorded.
3. **The last STEP edge after an e-stop is within 100 us**, as #12, from an IRAM-safe interrupt.

Not fixed: the watchdog timeout of the main board. The task watchdog is 5 s and the interrupt
watchdog 300 ms in `sdkconfig.esp32s3`, the defaults of the IDF and never chosen. The STEP stops by
itself in about 32 ms when the ring runs dry (31.20 ms measured), but DRIVER_ENABLE keeps its level and
the bed heater gate may keep it if its PWM is in hardware, which was not checked. It is decided after
the bench measurement of what each output does during a hang. The pull-downs of the heater gate of
the toolhead (PB13) and of STEP and DIR of the main board are not recorded in `hardware.md`.

### Session A: e-stop across the link and silence (2026-11-22)

Images `main_failsafe` and `toolhead_failsafe` of `spikes/can-link` (mode 8). The toolhead on the CAN
bus, powered from USB, its heater disconnected, no motor, VM of the drivers off. DRIVER_ENABLE
(GPIO 8) is read as the level of the pin, which does not depend on VM. Analyser at 24 MHz, one
capture of 70 s covering two cycles of 30 s (1,680,000,022 bytes for 1,680,000,000 requested; wall
clock 72.5 s including the start-up of `sigrok-cli`). D0 main GPIO 2 (marker), D1 GPIO 8, D2 GPIO 38,
D3 toolhead PB3 (mirror of PB13, the heater), D4 toolhead PB9 (marker of the cut decision). The
analysis is `spikes/can-link/tools/analyze_failsafe.py`; the capture is not kept.

| Criterion                                                               | Measured                        | Limit                     |
| ----------------------------------------------------------------------- | ------------------------------- | ------------------------- |
| 3. E-stop of the main board to the heater cut of the toolhead           | 0.143 ms (2 of 2)               | 20 ms                     |
| 3. E-stop of the toolhead to ENABLE high and gate low of the main board | 0.081 and 0.082 ms (3 of 3)     | 20 ms                     |
| 2. Last SYNC to the heater cut on silence                               | 300.098 and 300.100 ms (2 of 2) | 300 ms plus about 10.1 ms |

- The 0.143 ms from the main board is one frame time (143 us, L1). The marker of the decision on
  the toolhead (D4) rose 0.142 ms after the e-stop mark of the main board. In the other direction
  the heater cut and D4 are the same edge and the outputs of the main board follow 0.081 ms later.
- ENABLE and the gate of the main board change on the same sample as its marker (resolution
  0.042 us). Only the level of the pins is measured, not that a driver switches its outputs off.
- The console of the main board agreed over the whole run: both nodes ACTIVE, `tec` 0, `rec` 0, no
  bus-off, no failed frame. At 277 s the toolhead counted 4 e-stop frames received, 4 cuts by e-stop,
  4 cuts by timeout and 4 e-stops raised.
- The toolhead started in the middle of a cycle, so its first cycle counted no e-stop received (the
  frame at 5 s of that cycle had gone before it ran).
- The file has 22 bytes beyond the requested size. They are read as edges at the end of the capture
  and are cut off by the analysis.
- Not covered: latency under a saturated bus (the e-stop frame has the identifier 0x000, above all
  others, and was measured on a bus with the SYNC only), an e-stop raised by a physical input
  (none is in `hardware.md`), more than two or three repetitions of each, and the cable pulled.

### Session B: the hang of the main board (2026-11-22)

Image `exp3_hang` of `spikes/step-generation`, the build at the default optimisation, the task
watchdog watching the idle task of both cores with panic (5 s unless `wdt` is given) and the interrupt
watchdog at its default of 300 ms on both cores. The board as a WiFi station, no network load, no motor,
VM off. One stream of 60 s at 40,000 steps/s on three axes; the hang starts 3 s after the stream
(`at`). D0 marker (high from the start of the stream, falls at the hang), D1 DRIVER_ENABLE, D2 GPIO 38
(the gate), D5 STEP X (GPIO 15). 24 MHz, 22 s per run (68 s for the baseline). The analysis is
`spikes/step-generation/tools/analyze_hang.py`. The captures are not kept, except that they were
checked against their size: `sigrok-cli` stopped after 1.3 s in 5 of about 17 attempts ("Device only
sent ..."), and every such capture was repeated.

**Baseline (`hang=0`).** The stream lasted 60.105 s from the rise of the marker to its fall. STEP X
had 2,400,000 rising edges, the first 20.04 ms after the rise of the marker and the last 80.05 ms
before its fall; PCNT equalled the command on the three axes (2,400,000), with no descriptor error and
no late pulse. ENABLE rose and the gate fell 0.008 ms after the fall of the marker. A low pulse of
34 us on the gate before ENABLE falls is the arming code (it sets the level low, then high).

What each output does after the marker falls (the hang starts), one run each unless stated:

| Hang                              | Reset after | Last STEP X edge after the marker | ENABLE high after the marker |
| --------------------------------- | ----------- | --------------------------------- | ---------------------------- |
| 1, core 1 interrupts off (3 runs) | 304.5 ms    | 32.5 ms, before the reset         | 1,250.8 to 1,251.1 ms        |
| 3, core 0 interrupts off          | 304.2 ms    | 327.0 ms, after the reset         | 1,249.6 ms                   |
| 2, core 1 task in a loop          | 5,003.2 ms  | 5,026.0 ms, after the reset       | 5,949.8 ms                   |
| 4, core 0 task in a loop          | 5,001.7 ms  | 5,000.5 ms, before the reset      | 5,947.4 ms                   |
| 2 with `wdt=1000`                 | 1,003.1 ms  | 1,025.9 ms, after the reset       | 1,949.6 ms                   |
| 4 with `wdt=1000`                 | 1,001.3 ms  | 1,024.1 ms, after the reset       | 1,947.3 ms                   |
| 5, `esp_restart()`                | 47.7 ms     | 46.5 ms, before the reset         | 993.6 ms                     |
| 6, `abort()`                      | 1.9 ms      | 24.7 ms, after the reset          | 947.4 ms                     |

- **The STEP stops by itself only when the fill stops.** With the fill interrupt dead (hang 1) the
  ring ran dry in 32.5 ms (32.549, 32.493 and 32.482 ms in three runs), as the 31.20 ms of experiment 4
  and the 32.8 ms of the ring predict. A task in a loop on either core (hang 2 and 4) leaves the fill
  interrupt on core 1 running, so the STEP went on for the whole watchdog timeout: 5 s, or 1 s with
  `wdt=1000`. A hang of core 0 with interrupts off (hang 3) did the same until the reset at 304 ms.
- **ENABLE stayed low (armed) from the hang until 945.4 to 946.6 ms after the reset**, in the nine
  runs whose reset time was read. The image sets it high only when it boots, and between the reset
  and that moment the pin read low in the capture. The time from the hang to ENABLE high is
  therefore the watchdog timeout plus about 0.95 s: 1.25 s for the interrupt watchdog and 5.95 s for
  the task watchdog at 5 s. The criterion of the issue was the timeout plus 50 ms. GPIO 8 has no pull-up, so
  the line floated between the reset and that moment and read low; what held it low was not isolated (the enable
  inputs of the drivers, with VM off, are the candidate).
- **The gate held high by the CPU (`gate=1`) never fell**, in any run, through the hang, the reset and
  the remaining seconds of the capture. After the reset nothing drives the pin, and it read 1 until the
  end of the capture. The same level was read at the start of every capture, with the pin not driven.
  It was measured on the board with the power off that GPIO 38 has no pull-down and that GPIO 8 has no
  pull-up; `hardware.md` said the opposite for both and was corrected. The gate therefore floats after a
  reset and read high on the analyser; what pulls it high (the analyser input or the board) was not
  isolated.
- **The gate on the hardware PWM (`gate=2`, LEDC at 20 Hz) kept toggling through the reset.** In the
  run kept for inspection (hang 1) the intervals between edges were 25.002 ms throughout, with no
  restart of the phase at the reset (about 10.28 s), and the gate was still toggling at the end of
  the capture 12 s later, with the board idle and ENABLE high. The other two `gate=2` runs (hang 1
  and hang 2) had their last gate edge at the end of the capture too. The image does not drive the
  pin between its boot and the next `/go`, so the peripheral was not reset by the interrupt watchdog
  or the task watchdog. This was measured with those two watchdogs only; `esp_restart()` and
  `abort()` were not run with `gate=2`.
- **One STEP edge came 22.8 ms after the reset** (22.807 to 22.810 ms) in 5 of the 7 runs in which the
  stream was playing at the reset (hang 2, 3, 6, and the two with `wdt=1000`); it did not come after hang 4
  at 5 s or after `esp_restart()`, nor in the three runs of hang 1 (the stream had stopped 270 ms
  before the reset). In the run of hang 6 it is one edge (26 edges after the marker, 25 of them the
  stream until the reset). It was looked at again on 2026-11-22 with STEP Y (GPIO 6) and STEP Z (GPIO 4)
  also on the analyser: it is **one pulse of 1.000 us on STEP X only**, at 22.809 and 22.810 ms after the
  reset, in 2 of 2 runs of hang 6 with `gate=1` at 24 MHz; STEP Y and STEP Z had no edge, so it is not the ring
  playing on through the reset. It did not come in 2 of 2 runs of hang 6 with `gate=0` at 12 MHz (a 1 us
  pulse is 12 samples at that rate), nor in one run of hang 3 with `gate=0`, nor in one of hang 3 with
  `gate=1` (where the day before it had). The pulse depends on something else than the hang, and the cause
  is not isolated. GPIO 15 is, by the pin table of the chip (not checked here), one of the pads of the 32 kHz
  crystal of the chip, which boot code may touch; a TMC2209 accepts a pulse of 1 us as a step, and DRIVER_ENABLE
  is low at that moment, so the X motor could take one microstep after a reset.
- The capture of hang 2 with `gate=1` was cut short at 15 s, 17 ms after the reset, before ENABLE
  rose; its STEP and reset times are used and its ENABLE time is not.
- Not covered: the brown-out (there is no switchable supply), the power-up with VM on and the real
  drivers, `gate=2` with hang 2 to 6, a hang during a flash operation, and the STEP and DIR of a planner
  that stops feeding the fill.

### Verdict (#26)

Not decided: the issue stays open. Measured against the values fixed before measuring:

| Criterion                                              | Result                                                               |
| ------------------------------------------------------ | -------------------------------------------------------------------- |
| 1. Last STEP edge within 100 us of an e-stop           | As in #12, from an IRAM-safe interrupt; not repeated here            |
| 1. Outputs safe within the watchdog timeout plus 50 ms | Not met: ENABLE high 0.95 s after the reset (1.25 s and 5.95 s)      |
| 2. Heater cut within 300 ms plus the local bound       | Met: 300.1 ms after the last SYNC                                    |
| 3. E-stop reaches the other board within 20 ms         | Met: 0.143 ms and 0.081 to 0.082 ms                                  |
| 4. Every output safe from power-up to the end of init  | Not met: no pull-down on GPIO 38, no pull-up on GPIO 8; no brown-out |

Decisions of 2026-11-22 and what stays open:

- **Watchdog timeout of the main board: the number is deferred to phase 2.** A task in a loop leaves the STEP
  running for the whole timeout (5 s by default) in the spike, because its stream is closed-form and needs no
  task. With a planner feeding the fill, a hung planner starves the queue and the STEP stops by itself within
  the 32.8 ms of the ring, and the watchdog bounds only ENABLE and the gate; that was not measured with a
  real planner. The value is chosen in phase 2 with the load of core 0 measured: 1 s risks resets, as core 0
  starved its own idle watchdog under the network flood of experiment 3.
- **DRIVER_ENABLE low after a reset: accepted and documented** as a known limit, to be reviewed before the
  motors are driven for real. The built board has no pull-up and it was decided that no resistor is added for
  now. A hung machine keeps its drivers armed for the watchdog timeout plus about 0.95 s.
- **The heater gate: the design is deferred to phase 7.** The built board has no pull-down, none is added for
  now, and the heaters stay disconnected until then. The requirement recorded now: the gate is in a defined state
  at reset, and no PWM survives a reset (a hardware PWM did). Software PWM, the channel reset at the start of boot
  and a pull-down are the candidates; none is tested.
- **The STEP pulse after a reset** is open: one pulse on X only, not isolated (see above).

## Print from SD with an upload running (#23)

Run on 2026-11-14 and 15 (IDF 6.0.1, `spikes/sd-print`, main board, no motors, no step stream). One
card: SDHC "SA32G", 32 GB, FAT, SPI at 20 MHz on GPIO 39 to 42. A second card, the WiFi upload and
the step stream are not covered.

- **SD latency (question 1), one card, 4 KB reads and 16 KB writes:**

  | Phase                                   | Result                                                          |
  | --------------------------------------- | --------------------------------------------------------------- |
  | Read, flat out, 150 s                   | 1.3 MB/s, mean 3.0 ms per 4 KB, max 3.9 ms, none over 10 ms     |
  | Write, 48 MB                            | 442 to 452 KB/s, 16 to 32 ms per block                          |
  | Write stalls                            | 1.31 to 1.37 s every 4.7 s (27 of 3,072 blocks over 100 ms)     |
  | `fsync` every 1 MB                      | max 45 ms                                                       |

  Reads alone never paused. The pauses belong to writes, and a read that meets one waits the same
  1.3 s.
- **Parse throughput (question 2):** a G0/G1 parser (integer and `float` arithmetic, no `double`)
  on a 32 KB text buffer, 5 s per run: 141,000 lines/s for lines of 34 bytes (7.1 us per line),
  134,000 for lines of 37 bytes with four decimals (7.4 us), 317,000 for terse lines of 13 bytes
  (3.2 us). Core 0 and core 1 differ by less than 0.3%. A path of 0.05 mm segments at 500 mm/s is
  10,000 lines/s (7% of a core) and 0.025 mm is 20,000 (14%): the margin is 14 and 7 times, over
  the proposed 2. The text comes from RAM and the parser leaves out planning and step conversion.
- **Reader and upload on one FatFS (question 4, the card side):** a reader paced at a print's byte
  rate (292 KB/s, 4 KB blocks) while a writer fills a second file at full speed on the other core,
  180 s each:
  - Writer with no pause between blocks, priority above the reader's: **the reader completed no
    read in 180 s** (0 KB/s against 292), the writer 421 KB/s. The writer takes the FatFS lock
    again before the reader gets it.
  - Writer pausing 2 ms after each block: the reader gets 95 KB/s on average (target 292), each
    read waits for the block being written (mean 42 ms) and meets the 1.3 s stall, the writer 381
    KB/s.
  An upload that writes without pause leaves nothing for a print on the same file system, and
  with a pause the print still gets a third of its rate.
- **Read-ahead (question 3), arithmetic from these figures:** the worst pause seen, 1.37 s, at
  292 KB/s is 400 KB, or about 12,000 lines of 34 bytes, 800 KB with the proposed margin of 2. The
  pause occurred only while writing, not in the read-only run. Parsed segments take more than
  their text, so the queue in RAM is larger than the read buffer.
- Not measured: the second card, the WiFi upload (the PC side exists in `load_pc.py` for
  `step-generation`), the effect on the step stream and the web server, and the 30 minutes of
  criterion 1. How the upload and the print share the card (one task owning it, a pause while
  printing, or a pause between blocks) is not decided.

## Resource budget with every subsystem running (#22, experiment 8)

Status: measured; the criteria were revised and are met at an upload of 200 KB/s with the print
path on core 1; the e-stop latency with that load is measured (see "Decisions" and "E-stop
latency with the print path on core 1" below).
`resources.md` and the ADR are not written. Run on 2026-11-15 (IDF 6.0.1, `exp8`, `exp8_cache` and `exp8_fast`
environments of `spikes/step-generation`, main board, no motors, drivers disabled, VM 12 V on for
the TMC UART). The criteria and the load are in the issue.

Load, together with three axes at 40,000 steps/s and the fill in the GDMA interrupt on core 1:
WiFi station, HTTP at 20 requests per second, a WebSocket pushing a status message at 10 Hz, an
upload to a sink in RAM, the SD card read at 300 KB/s through the G-code parser into a stand-in
planner (float maths, 256 blocks) drained at the line rate, the CAN chain in self-test on the
real transceiver, the TMC UART polled for the three drivers, the NeoPixel on RMT. PC side:
`tools/load_realistic.py`. All three builds use `CONFIG_COMPILER_OPTIMIZATION_PERF` and the task
watchdog on the idle tasks of both cores, with panic.

| Environment  | Adds                                                        | Internal RAM free at boot | With every subsystem up |
| ------------ | ----------------------------------------------------------- | ------------------------- | ----------------------- |
| `exp8`       | nothing                                                     | 295,315 B                 | 106,471 B               |
| `exp8_cache` | 32 KB instruction cache                                     | 278,931 B                 | 90,259 B                |
| `exp8_fast`  | 32 KB instruction cache and `CONFIG_LWIP_IRAM_OPTIMIZATION` | 266,131 B                 | 77,459 B                |

- The largest free block with every subsystem up is 31 to 32 KB in all three.
- GDMA: 3 of 5 AHB channels free with every subsystem up.
- Interrupts on core 0, all level 1: TWAI, SPI2 (SD), UART1 (TMC), RMT (shared), AES, the system
  timers and the watchdog timer. On core 1: `DMA_OUT_CH0` (the ring) and PCNT (shared). 18
  interrupts are free for general use. No allocation conflict was seen.

### Every task on core 0

Core 0 idle is from the FreeRTOS run-time statistics over the second minute unless noted; RAM is
the lowest internal free since boot. One run each.

| Environment  | Upload asked | Run   | Core 0 idle          | RAM lowest | Notes                            |
| ------------ | ------------ | ----- | -------------------- | ---------- | -------------------------------- |
| `exp8`       | 1,000 KB/s   | 165 s | 0.2 to 0.3%          | 84,247 B   | task watchdog reset              |
| `exp8_fast`  | 1,000 KB/s   | 300 s | 7.3 to 7.8%          | 50,899 B   | load delivered in full, no reset |
| `exp8_fast`  | 500 KB/s     | 130 s | 20.7%                | 52,619 B   |                                  |
| `exp8_fast`  | 250 KB/s     | 130 s | 29.4%                | 53,851 B   |                                  |
| `exp8_fast`  | 0            | 130 s | 44.3%                | 58,195 B   |                                  |
| `exp8_cache` | 200 KB/s     | 130 s | 20.6%                | 67,879 B   |                                  |
| `exp8_cache` | 100 KB/s     | 130 s | 27.6%                | 75,071 B   |                                  |
| `exp8_cache` | 0            | 130 s | 39.7% (first minute) | 77,163 B   | second-minute line missing       |

- **The load fixed in the issue does not fit.** With an upload of 1 MB/s no configuration keeps
  30% of core 0 idle. The soak below uses 200 KB/s.
- **`exp8`:** the task watchdog triggered on `IDLE0` at 192 s of uptime with `wifi` running. The
  board took about 540 KB/s of the 1,000 asked and about 13 of the 20 HTTP requests per second,
  with `tcpip` at 45% and `wifi` at 34% of core 0. After the reset the load ran on with no step
  stream and no CAN chain and core 0 stayed near 1% idle: the network alone saturates core 0 in
  this build.
- **The step stream was not affected in any run:** 0 descriptor errors, 0 late pulses, lookahead
  floor 61 to 63 of 64, also in the run that ended in the reset.
- Without the network load (`exp8_fast`, the minute after the load stopped, everything else
  running) core 0 was 62.3% idle. With no upload the SD task is the largest user of core 0: 22%
  (read and parser), against 25% for `tcpip`, `httpd` and `wifi` together.
- The lwIP code in RAM gives about 10 points of core 0 and costs about 15 KB; the 32 KB cache
  costs about 16 KB and is what lets the board carry the load without the reset. `exp8_fast`
  keeps 30% idle up to about 250 KB/s but is under 64 KB of RAM at every rate; `exp8_cache` keeps
  the RAM but drops under 30% idle above about 80 KB/s.

### Print path on core 1

The SD task (read and parser), the stand-in planner, the block consumer and the TMC poll pinned
to core 1, beside the fill interrupt (`layout=1` of `/go`). `exp8_cache`, upload 200 KB/s.

| Item            | Every task on core 0, 130 s | Print path on core 1, 170 s |
| --------------- | --------------------------- | --------------------------- |
| Core 0 idle     | 20.6%                       | 43.5%                       |
| RAM lowest      | 67,879 B                    | 65,623 B                    |
| Longest SD read | 22 ms                       | 6 ms                        |
| Lookahead floor | 62 of 64                    | 60 of 64                    |
| TMC read errors | 23 of 31,602                | 64 of 78,684                |

30-minute soak in that configuration (1,800 s, one run), against the criteria of #22:

| Criterion                                       | Measured                                       | Result             |
| ----------------------------------------------- | ---------------------------------------------- | ------------------ |
| 1. Internal RAM free at least 64 KB (lowest)    | 63,175 B                                       | **fail, by 825 B** |
| 2. Core 0 at least 30% idle                     | 42.4 to 43.6% in 25 samples                    | pass               |
| 2. Core 1 at most 30%                           | fill 9.5%; the whole core about 43% (estimate) | not decided        |
| 3. Task watchdog on both cores, no trigger      | 0 triggers                                     | pass               |
| 4. PCNT equal to the command                    | 72,000,000 on X, Y and Z                       | pass               |
| 4. No descriptor error                          | 0, and 0 late pulses                           | pass               |
| 4. Lookahead floor at least twice the worst gap | 30.7 ms (60 of 64) against 2.07 ms             | pass               |

- **RAM:** the lowest value was 65,587 B at 3 minutes, 65,299 B at 24 minutes and 63,175 B from
  about 28 minutes. Free at steady state 82 to 94 KB, largest block 31 KB.
- **Core 1:** the tasks moved take about 37% (`sd` 24.5%, `tmcpoll` 7%, `planner` 3.7%) and the
  fill interrupt 9.5% by the cycle counter (mean 48.4 us, maximum 189.3 us). The run-time
  statistics do not separate interrupt time, so the 43% is an estimate, not a measurement.
- **Gap between fill interrupts: 125.0 to 2,069.6 us** (nominal 512 us), against 474 to 550 us
  in experiments 3 and 5. The delay of up to about 1.5 ms, and the 189.3 us maximum of the fill
  interrupt, come from the statistics task of the experiment and not from the tasks on core 1
  (see "Source of the fill interrupt delay" below).
- **Load delivered:** 36,601 HTTP requests and 17,581 WebSocket frames with 0 errors, 366 MB
  uploaded, 558 MB read from the card (longest read 6 ms), 13,434,461 CAN frames with 0 failed
  and 0 bus-off.

### Only the computation on core 1

The parser as a task of its own on core 1 with the planner and the consumer, fed by the SD task
through a 32 KB stream buffer in PSRAM; the SD read and the TMC poll on core 0. `exp8_cache`,
upload 200 KB/s, 30-minute soak (1,800 s, one run).

| Item                           | Whole print path on core 1 | Only the computation on core 1 |
| ------------------------------ | -------------------------- | ------------------------------ |
| Core 0 idle                    | 42.4 to 43.6%              | 27.7 to 28.9%                  |
| Core 1 idle (tasks only)       | 62.9 to 63.4%              | 86.5%                          |
| RAM lowest                     | 63,175 B                   | 61,627 B                       |
| Gap between fill interrupts    | 125.0 to 2,069.6 us        | 143.3 to 2,148.6 us            |
| Fill interrupt, mean / maximum | 48.4 / 189.3 us            | 48.7 / 190.4 us                |
| Lookahead floor                | 60 of 64                   | 60 of 64                       |
| PCNT against command           | equal, 72,000,000 per axis | equal, 72,000,000 per axis     |
| Task watchdog triggers         | 0                          | 0                              |
| TMC read errors                | 672 of 813,240             | 370 of 483,912                 |

- The SD read alone takes 16.8% of core 0, the parser 7.9% and the planner 3.8% of core 1.
- This layout misses the 30% idle of core 0 and the 64 KB of RAM (the parser task adds its stack
  and a 4 KB block), and the gap between fill interrupts is the same as with the whole print
  path on core 1. It buys nothing over that layout in these measurements.

### Source of the fill interrupt delay

The gap between fill interrupts printed every 10 s, the print path placed by an option of `/go`
(`layout`) and the statistics task switched by another (`stats`). `exp8_cache`, upload 200 KB/s,
130 s per run, one run each.

| Print path                     | Statistics task | Largest gap per 10 s interval                   | Fill interrupt maximum |
| ------------------------------ | --------------- | ----------------------------------------------- | ---------------------- |
| Every task on core 0           | off             | 521 to 528 us                                   | 50 us                  |
| Whole print path on core 1     | off             | 551 to 568 us                                   | 50 us                  |
| Only the computation on core 1 | off             | 530 to 543 us                                   | 50 us                  |
| Only the computation on core 1 | on              | 530 to 546 us, and 1,478 and 1,555 us (2 of 15) | 143 us                 |

- **The delay is an artefact of the measurement.** With the statistics task off the gap stays
  within 60 us of the nominal 512 us in the three layouts and the fill interrupt takes at most
  50 us. With it on, the two intervals that hold a statistics snapshot (one per minute) show
  1.5 ms, the fill interrupt maximum rises to 143 us and the lookahead floor drops by one buffer
  at each snapshot. The snapshot calls `uxTaskGetSystemState` on core 0; how that delays an
  interrupt on core 1 was not looked at.
- The SD read and the TMC poll on core 1 add about 30 us to the largest gap, not milliseconds.
- For the product: a call that walks the task list is not made while the machine moves, or its
  effect on the fill interrupt is measured first.
- The run with every task on core 0 and the statistics on was not made: the SD card did not
  mount (below).

### Bugs and constraints found in experiment 8

- **The SD card did not mount at 2 of 6 boots** in the last series (`esp_vfs_fat_sdspi_mount`
  returned `ESP_ERR_INVALID_ARG` once and `ESP_ERR_INVALID_SIZE` once), each time at the boot
  that followed a run, and mounted at the next boot. Every earlier boot of the day mounted. The
  board is reset by the console logger while the card is being read and the card keeps its
  supply; cause not isolated.

- **TMC drivers silent after a watchdog reset.** After the software reset of the `exp8` run the
  three drivers stopped answering (7,353 errors in 8,164 reads) and stayed silent across a
  reflash and two board resets until VM was switched off and on. The same state as in
  experiment 7B. Cause not isolated.
- **TMC UART read errors of about 0.08%** (672 in 813,240 in the soak), at about the same rate
  with core 0 idle or saturated and with the poll on either core, so not CPU starvation. Cause
  not isolated.
- The planner queue was empty at 129,053 polls of the consumer in the soak. Whether that is the
  pacing of the stand-in or a real underrun was not looked at.
- Some statistics lines did not reach the console log (25 of 30 in the soak).

### Upload rate with the print path on core 1

`exp8_cache`, whole print path on core 1. The 200 KB/s row is the soak above; the other two are
190 s each, one run, on the later build in which the parser is a task of its own (a few KB more
internal RAM than the build of the soak, so the RAM column is not one series).

| Upload   | Run    | Core 0 idle   | RAM lowest | Core 1 idle (tasks only) | Largest gap between fill interrupts |
| -------- | ------ | ------------- | ---------- | ------------------------ | ----------------------------------- |
| 200 KB/s | 30 min | 42.4 to 43.6% | 63,175 B   | 62.9 to 63.4%            | 2,069.6 us (statistics task)        |
| 300 KB/s | 190 s  | 32.1 to 32.3% | 59,815 B   | 59.1 to 59.3%            | 558 us                              |
| 500 KB/s | 190 s  | 20.2 to 20.4% | 58,063 B   | 57.7 to 57.9%            | 564 us                              |

- No descriptor error, late pulse, failed CAN frame, HTTP or WebSocket error or watchdog trigger
  in either short run.
- The cost is not linear: 11 points of core 0 from 200 to 300 KB/s, 12 from 300 to 500.
- 300 KB/s keeps 30% idle by 2 points in a 190 s run; 500 KB/s does not.

### Decisions

It was decided on 2026-11-15 that:

1. **Upload while the machine moves is limited to 200 KB/s.** It is the only rate with a
   30-minute soak and leaves 12 points over the idle criterion of core 0. The load fixed in #22
   (1 MB/s) is replaced by it.
2. **Criterion 1 is 56 KB of internal RAM free (lowest since boot)**, not 64 KB. The soak
   reached 63,175 B with 82 to 94 KB free at steady state. The largest free block (31 KB) is a
   separate risk that the criterion does not measure.
3. **Criterion 2 for core 1 is: the fill at most 30%, the whole core at most 60%.** Measured:
   9.5% for the fill and about 43% for the whole core (an estimate).
4. **The whole print path runs on core 1** (SD read, parser, planner, consumer, TMC poll),
   subject to the e-stop latency with that load meeting the 100 us of #12, which is measured
   before the ADR is accepted.

With these, the soak at 200 KB/s meets every criterion. The whole of core 1 rests on an
estimate, and the RAM figure is from the build before the parser became a task of its own.

### E-stop latency with the print path on core 1

Run on 2026-11-15, after the decisions above. Environment `exp8_estop`: `exp8_cache` with the
GPTimer interrupt allocated cache-safe (`exp4_gptimer_safe.defaults`, as in the experiment 4 run
that met the criterion) and a 180 s phase. A GPTimer alarm fires every 7.919 ms while the stream
runs, a prime number of microseconds so that it sweeps every phase of the 512 us fill interrupt
and of the 1 ms tick, and the delay from the alarm to the callback is recorded at 0.1 us. The
interrupt is placed on core 0 or on core 1 by `estop=1|2` of `/go` and its level is set by
`eprio=2|3` (the driver's default is level 1, the level of the fill interrupt; the level given
was read from `esp_intr_dump`). Upload 200 KB/s, statistics task off, one run each.

| Interrupt on | Level | Print path | Alarms | Mean   | Maximum | 20 to 50 us | 50 to 100 us | 100 us or more |
| ------------ | ----- | ---------- | ------ | ------ | ------- | ----------- | ------------ | -------------- |
| Core 0       | 1     | Core 1     | 22,745 | 1.8 us | 44.5 us | 25          | 0            | 0              |
| Core 0       | 3     | Core 1     | 22,740 | 1.7 us | 56.2 us | 26          | 1            | 0              |
| Core 1       | 1     | Core 1     | 22,746 | 4.1 us | 50.9 us | 1,359       | 21           | 0              |
| Core 1       | 2     | Core 1     | 22,739 | 1.7 us | 57.9 us | 32          | 2            | 0              |
| Core 1       | 3     | Core 1     | 22,745 | 1.7 us | 57.1 us | 22          | 2            | 0              |
| Core 1       | 1     | Core 0     | 22,742 | 3.9 us | 51.4 us | 1,332       | 23           | 0              |

- **The print path on core 1 does not lengthen the delay.** With the interrupt on core 1 at
  level 1 the maximum and the distribution are the same with the print path on core 1 and on
  core 0. The maximum equals the longest fill interrupt (50.3 and 50.4 us in the two runs): at
  the same level the alarm waits for the fill, which takes 48.4 us of every 512 us.
- **A higher level on core 1 removes the wait for the fill but not the maximum.** At level 2 or
  3 the alarms between 20 and 50 us fall from 1,359 to 32 and 22 and the mean from 4.1 to
  1.7 us; level 3 gives nothing over level 2. One or two alarms in 22,700 are still over 50 us,
  with a maximum of 57.1 to 57.9 us. The fill interrupt, now interrupted by the alarm, takes at
  most 53.5 us instead of 50.3 us.
- **On core 0 the level changes nothing:** the distribution at level 3 is that of level 1 (25
  and 26 alarms between 20 and 50 us), and the maxima of 44.5 and 56.2 us are one or no event
  of a tail this rare.
- **The remaining tail of about 57 us is the same at levels 2 and 3 and on both cores.** Its
  cause is not isolated; something that masks every level up to 3, a critical section for
  example, is a hypothesis.
- **Only the delay was measured; the stream was not stopped.** Added to the 4.2 us of the
  abort and the 2.6 us to the last STEP edge of experiment 4, the request to the last edge is
  at most about 65 us in the six runs, against the 100 us criterion of #12. This is a sum of
  separate measurements, not one measurement.
- At level 1 on core 1 the delay follows the length of the fill, which grows with the step
  rate; at level 2 or above it does not. What that is worth at 80,000 steps/s was not measured.
- The step stream was not affected in any run: PCNT equal to the command (7,200,000 per axis),
  0 descriptor errors, 0 late pulses, lookahead floor 63 of 64, no watchdog trigger. Gap
  between fill interrupts 447.7 to 576.1 us.
- A first attempt at the level 1 run on core 1 with the print path there ran without the SD
  task and the parser, because the card did not mount at that boot (1 of 8 boots in this
  series, again the boot that followed a run). It gave a maximum of 50.3 us and is not in the
  table.
- Not covered: the source of the 57 us tail; 80,000 steps/s; an abort of the stream under this
  load, with the analyser, and what an abort at a higher level does to a fill it interrupts;
  repeats.

### Not covered

- A 30-minute soak with the statistics task off and with the parser as a task of its own, a
  direct measurement of the whole of core 1, the real planner and generator, 80,000 and 110,000
  steps/s with the print path on core 1, and repeats (every figure is one run).
- `resources.md` and the ADR of the issue.

## Hotend control cost and local cut-off (#21)

Status: measured on 2026-11-21 on the toolhead alone (the cost of the float and of the integer path, the
cut-off) and beside the extruder's stream, with the CAN, the step interrupt and the stop deadline running (the
jitter of the loop over ten minutes). All three criteria are measured; the decision between float and fixed
point is not made, and the open sensor, the short and the ADC conversion are left to #68. The code is
`spikes/hotend-cost/` (the math, the host check and the analyser readings) and the images `toolhead_hotend`
and `toolhead_l3a_hotend` in `spikes/can-link` (`683a1df`, `50fefac`, `1df544f`, `4ac0771`, `b9d6050`).

### Host check

`hotend_sim` compares the two paths with no assumption about cycles. The float conversion of an ADC
count by the Beta equation (NTC 100 kOhm B3950 with a 4.7 kOhm pull-up on PA3, `hardware.md`) is 0.0001
C from a `double` reference over every count from 0 to 300 C. A table with linear interpolation is 0.18 C
from it with 257 entries (514 bytes) and 0.09 C with 513; one count of the ADC is 0.13 C at 25 C and 0.59
C at 300 C. One iteration of the float path is 10 operations for the conversion (1 integer to float, 3 add
or subtract, 3 multiply, 2 divide, 1 log) and 12 for the PID, each a library call on the Cortex-M0+; the
integer path is a table read and three 32-bit multiplies. In a closed loop of 300 s around a model of a
40 W block the two controllers stay 0.07 C apart (overshoot about 3.4 C, within 1 C from 224 s), and the
integer PID gives the same result in 32 bits as in 64 over two million random steps, also at ten times the
gains. The gains and the limits are those of the spike and are not tuned for a real block.

### Bench

`toolhead_hotend`, the heater physically disconnected and a resistor of 5% from PA3 to ground in place of
the NTC (99 kOhm, about 25 C; 10 kOhm, 88 C; 1 kOhm, 184 C; 300 Ohm, 258 C). Every 10 ms the count is read
and compared with the limits of the cut-off on the raw count (250 C, a count of 273 or less; an open sensor
at 4076 or more; a short at 20 or less; a read that fails counts as a fault); every 10th sample one
control iteration runs, in float or in integers, taking turns every 5 s, and its duty makes a PWM of 100
ms on PB13. The analyser at 8 MHz reads PB3 (a mirror of PB13), PD3 (high from the count being read to the
duty being computed), PB4 (rises where the compare finds a fault) and PB9 (the path in use).

| Resistor | Float, one iteration (mean, min to max) | Integer, one iteration (mean, min to max) |
| -------- | --------------------------------------- | ----------------------------------------- |
| 99 kOhm  | 113.3 us (109.6 to 118.9)               | 1.3 us (1.2 to 1.5)                       |
| 10 kOhm  | 115.9 us (112.9 to 118.8)               | 1.3 us (1.2 to 1.4)                       |
| 1 kOhm   | 114.3 us (109.6 to 118.0)               | 1.3 us (1.2 to 1.4)                       |

- The float iteration takes about 7,250 cycles at 64 MHz and 0.11% of the core at 10 Hz; the integer one
  about 83 cycles and 0.001%, 87 times less. The cycles are the width at 64 MHz and not a count, and the
  width includes two stores of the busy pin. The float time moves by 2 to 3 us with the value read.
- The period of 100 ms has a jitter of at most 0.9 us peak to peak in either path, with no CAN and no
  step interrupt.
- With the count far from the setpoint of 215 C the duty is saturated and PB13 stays high, so no edge is
  seen in these captures; in the capture of the cut-off the PWM shows as dips of 6 to 10 ms of PB13 where
  the reading was a little above 215 C.
- Cut-off: in a capture of 45 s the resistor was changed by hand and the analyser saw four faults (at
  3.8, 11.8, 24.3 and 32.3 s). The heater output went off 0.12 us after the marker in each, which is one
  sample of the analyser, and came back within 0.1 s of the marker falling, which the firmware does 1 s
  after the count is good again.
  Which resistor or fault each was is not known, because the order was not written down: that 300 Ohm trips
  was shown by the host, that the cut-off works is shown by the bench, but the open sensor and the short
  are not shown apart on the bench. A first fault came earlier than asked, and between two others the
  reading passed through intermediate values while the resistor was moved.
- Worst case from an over-temperature to the heater off: a sample every 10 ms plus the longest iteration
  seen (129 us) is 10.13 ms, against 20 ms proposed. The conversion of the ADC (173 cycles at 16 MHz by its
  configuration, about 11 us) and the overhead of the HAL are on no pin and are not in that figure.

### Step 3: the loop beside the extruder's stream

Measured on 2026-11-21 with `toolhead_l3a_hotend` (`4ac0771`, `13a3873`, `b9d6050`): the image of the L3a (the step
stream over CAN, the receive path, the stop deadline) with the same loop running in its main loop, the main board on
`main_l3a_pull` and then on `main_l3a_long`, the CAN connected, the heater PHYSICALLY DISCONNECTED and a 99 kOhm
resistor on PA3. The PWM is fixed at 50% so that it has edges to time with a static reading; the PID still runs. The
analyser reads PB3 (the heater mirror), PD3 (an iteration), PB4 (the STEP mirror), PB8 (the step interrupt) and PB9
(the fault marker). Two captures: 100 s at 8 MHz with the 300 Ohm put in by hand, and 700 s at 4 MHz.

Ten minutes, 700 s and 6,999 iterations of the loop, with 75 runs of pressure advance (plus the start of one that the
reset of the main board cut) at 13,000 steps/s: 4,170,375 steps, as many as the toolhead counted, `late` 0, no frame
dropped, `tec` and `rec` 0, no bus-off.

| An iteration, width                                        | Float, mean (min to max) | Integer, mean (min to max) |
| ---------------------------------------------------------- | ------------------------ | -------------------------- |
| With a step in the last 20 ms (2,133 and 2,074 iterations) | 105.5 us (97.0 to 126.0) | 0.9 us (0.8 to 10.2)       |
| With no step (1,366 and 1,426 iterations)                  | 99.2 us (97.0 to 118.2)  | 0.9 us (0.8 to 1.0)        |

- The period of 100 ms with the stream on has 4,131 intervals between 99.895 and 100.127 ms, a jitter of **231.8 us
  peak to peak, 0.23% of the period**, against 10% proposed; with the stream off it is 22.7 us (0.023%). The median
  interval is 1.0 us from the mean, 99% are within 7.6 us, and 13 of 7,004 intervals (0.19%) are more than 50 us
  away. The largest is one iteration that began 116 us late, followed by an interval that made it up (at 198.9 s);
  the cause was not investigated. The first capture of 100 s gave 15 us, the second 232 us: the longer run found the rare
  late start.
- The step interrupt makes 8,340,826 entries (two a step), 2.11 us on average and 11.2 us at most, 2.70% of the core over
  the 651 s in which steps were made. The loop adds about 0.1%.
- The float iteration is slower by about 6 us on average when the stream is on, and up to 126 us, which is a step or
  FDCAN interrupt preempting it; the integer one reaches 10.2 us for the same reason.
- The high time of the PWM of 50% is 50.005 to 50.111 ms over 6,998 periods (105.8 us peak to peak).
- In the first capture, with the 300 Ohm put in by hand in the second run, the heater output went off 0.12 us after
  the marker in each of the two faults it showed (the second is probably the contact on the way back), under the load.
  A reset of the toolhead at the start of that capture held PB3, PB8 and PB9 high for 181 ms, and was left out of the figures
  (`analyze_hotend_load.py` recognises a long pulse on PB8). No fault happened in the ten minutes, and the worst case
  from an over-temperature to the heater off stays at about 10.1 ms.
- The float iteration takes 98 to 106 us here and took 113 to 116 us in the image of step 2, and the integer one 0.9 us
  against 1.3 us, from the same source: the code is placed or inlined differently in the two images, which was not
  investigated, so the absolute microseconds are not comparable from one image to the other.

### Against the criteria

1. One iteration in float at most 5% of the core with CAN at the planned load: 0.11% (105.5 us at 10 Hz, 126 us
   at most) beside the stream, which takes 2.70% for the step interrupt; met.
2. Jitter of the period at most 10% of the period over 10 minutes: 0.23% (231.8 us peak to peak) over 700 s and
   6,999 iterations with the stream on; met.
3. Over-temperature to the heater off within 20 ms: the heater output goes off 0.12 us after the marker, with the
   bus down and under the load; a bound of about 10.1 ms, with the conversion of the ADC left out (#68); met.
4. Float or fixed point: float costs 0.11% of the core and the integer path 87 times less, with a table of
   0.18 C. Nothing measured calls for leaving float; the decision for `thermal` is not made here.

## Cost of the tick types (#33)

Measured on 2026-11-22 with `spikes/can-link/shared/tick_bench.hpp`, the same code on both boards (`CAN_LINK_MODE` 10): the real
`Tick` (64-bit absolute) and `Ticks` (32-bit duration) of `lib/core`, against the 32-bit alternative with a wrap-safe
comparison. 100,000 iterations of each of seven kernels, three runs, the operands volatile so that nothing is folded.
The toolhead counts with TIM2 at the system clock (64 MHz, one count per cycle of the Cortex-M0+) and sends the results
over CAN; the image was delivered to the toolhead by the update path of #24 (7,452 bytes behind the launch stub). The main
board reads the cycle counter of the CPU (240 MHz) and prints them. The figures are cycles per iteration net of the loop
alone; the builds are the default of each environment (`-Og` on the main board), not the `-Os` of `conventions.md` §2, so
the ratios matter more than the absolute values.

| Operation                                   | Toolhead 32-bit | Toolhead 64-bit | Main 32-bit | Main 64-bit |
| ------------------------------------------- | --------------- | --------------- | ----------- | ----------- |
| Schedule the next step and compare with now | 6.0             | **32.0**        | 12.1        | 17.1        |
| Duration between two times                  | 3.0             | 8.0             | 5.0         | 6.0         |
| Convert to microseconds                     | 1.0             | 13.0            | 1.0         | 4.0         |

- The three runs agree to within 0.02 cycles per iteration on the toolhead and 0.05 on the main board.
- On the Cortex-M0+ the 64-bit schedule costs 26 cycles more than the 32-bit one, 0.41 us. At 13,000 steps/s that is
  338,000 cycles a second, 0.53% of the core, and 1.06% at the stress rate of 26,000. On the ESP32-S3 it costs 5 cycles
  more, 21 ns.
- The kernels read their operands from memory, so the figures include the loads (two for a 64-bit value). A step
  interrupt that keeps its absolute time in registers would cost less.
- Not measured: the product's flags, the real step interrupt of the toolhead with the 64-bit type in it, and the
  alternative of a 32-bit tick with a wrap-safe comparison in a whole module (only its operations).

## Spikes and the `double` rule (#52)

Non-negotiable 4 forbids `double`, and `tools/check_double_token.py` scans `lib/` and `targets/`
only. It was decided that the spikes are exempt, for these reasons:

- The step-generation firmware (`exp2`, `exp3`, `exp4`, `exp6`, `main.cpp`) has 42 uses, all in
  report code: `printf` arguments, averages and cycle-to-microsecond conversions, run in a task
  after the measurement. None is in the fill path or in an interrupt, where the code uses
  integers and `float`. The printed figures are the same to the print precision.
- The `can-link` firmware has none (its comments say so, even in prints). `motion-architecture`
  uses `double` only in its host test harness for reference values, not in firmware.
- Code moved from a spike into `lib/` or `targets/` loses its `double`. A new spike avoids it
  in firmware where that costs nothing, as `can-link` does.
- Not done: converting the 42 uses, which would need `exp2`, `exp3`, `exp4` and `exp6` run again
  on the bench, and scanning the spikes in CI.

## Architecture changes

`conventions.md` section 9 and `overview.md` were rewritten for `lib/<layer>` and
`targets/<image>` after this report; the reasoning is in ADR 0001.

`hardware.md` records the main-board module as read with `esptool` (ESP32-S3 QFN56 v0.2, 16 MB
quad flash, 8 MB embedded PSRAM), the SN65HVD230 on GPIO 14 / 21, and the TWAI behaviour with
no transceiver. No ADR yet for step generation; it waits for the verdict.

`extrusion.md` is new: the delivery of the extruder's steps to the toolhead, from ADR 0006.
`time.md` §3 and §5 carry the offset, jitter and skew measured in #19 and no longer list them as
undecided, and `overview.md` links the new document.

## Carried forward

- Issue #5 (closed): `lib_ignore` against the `TARGETS` table.
- Issue #9: the `stm32g0` link prints newlib stub and RWX segment warnings.
- Issue #12: the clock and ring decision and the acceptance of ADR 0002; the default chopper mode
  of the drivers. Experiments 4, 5, 6, 7A and 7B are run.
- Issue #17: the toolhead powered on the bus (#19) and a bus-off recovery.
- Issue #22: `resources.md` and the ADR for the core and task model, including the core and
  the priority of the e-stop interrupt.
- Issue #23: a second card, the WiFi upload during motion, the step stream and 30 minutes of
  file-fed motion; how the upload and the print share the card.
- Issue #25: a real power cut, `storage.md` and the ADR.
- Issue #19 is closed with ADR 0006. What it leaves: the criterion 4 restated as the timeout plus
  one step pulse period, not decided; a run of ten minutes, the queue depth against the lead and
  a bound on a segment's duration (#65); the pulse made by the timer in hardware (#66); the tick
  of 0.5 us end to end (#67); the cable-pull variant of L4 with its own images; #51 on the bench
  and the outlier bound of #50.
- Issue #21 is closed with this report. What it leaves: the open sensor and the short on the bench and the
  ADC conversion on a pin (#68); the choice between float and fixed point for `thermal`, not made.
- Issue #20: the motion architecture spike; the measured parts are in the sections above.
- Issue #32: the same trigger on Y_MIN and Z_MIN and with a real switch, under the network load and during a flash
  operation, a probe on Z and its repeatability, a probe on the toolhead over CAN, the mechanical effect of the dead stop
  and the cap on the fast speed (a bench with the machine). The decision is not revised by these measurements.
- Issue #27: the CPU of the API, the cost of a JSON library, the answer time of the API during a page load, the update of
  the `www` partition over the network and a cut of power during it, the cache headers, a print, an upload and the
  emergency stop through the interface. The files are in a 4 MB partition (ADR 0011, accepted); the adapter's scope is
  in the section above and the host spike is `spikes/moonraker-subset`.
- Issue #24: criterion 3 (the version checked at the handshake), where the configuration lives, the RAM and the
  option bytes, the stub write cut by a loss of power, a cut at random points of the update, the wedge of the
  bootloader after a host that stops in the middle of a command (a one-line fix of its parser is not tested), and a
  committed image that crashes at start (no second slot). The host side of Katapult is a spike on the main board;
  ADR 0010 is accepted and `update.md` describes the layout and the order.
- Issue #26: the watchdog timeout (phase 2, with a real planner), the design of the heater gate (phase 7), the
  STEP pulse of 1 us on X 22.8 ms after a reset (not isolated), the brown-out and the power-up with VM on.
  Neither the pull-up on DRIVER_ENABLE nor the pull-down on GPIO 38 is on the board and neither is added for now.
  `safety.md` is not written.
