# 0002. Step generation: a DMA-fed byte ring on the LCD_CAM peripheral

Status: Accepted
Date: 2026-11-15
Related: #12, #17, #22, #26, #32, #35, #38, #54, #61, [phase 0 report](../phases/00-spikes.md)

## Context

The main board has to emit STEP and DIR for three axes at up to R = 40,000 steps/s per axis with
edges accurate to 1 us, while core 0 carries WiFi, HTTP, CAN, the SD card and flash writes
(non-negotiables 1 and 2). The candidate mechanism (#12) is the LCD_CAM i80 peripheral fed by
GDMA from a circular ring of bytes: one byte per step-clock tick, STEP on bits 0 to 2 and DIR on
bits 3 to 5, with the PCNT counting the STEP pins independently. It is not a documented use of
the peripheral. Measured on the bench board (ESP32-S3 QFN56 v0.2, ESP-IDF 6.0.1, no motors,
drivers disabled), in the phase 0 report:

- **Clock and edges:** a 2 MHz clock gives a maximum edge error of 0.32 us (rms 0.13 us), 1 MHz
  0.66 us and 4 MHz 0.19 us; the STEP pulse is 1.958 to 2.042 us wide at every rate. Fill cost
  grows with the clock (10 / 12 / 15% of a core at R for 1 / 2 / 4 MHz, unoptimised).
- **Ring and load:** a ring of 64 x 1 KB (32.8 ms) never ran dry in two 30-minute soaks with the
  network flood, PSRAM copies and CAN at saturation, at R and at 2R: lookahead floor 63 of 64
  buffers, PCNT and the analyser edge count equal to the command (216 and 432 million steps). The
  fill in the end-of-buffer interrupt on core 1 takes 11.8% of the core at R, 20.9% at 80,000 and
  27.7% at 110,000 steps/s, and the ring and the network stack fit in internal RAM (103 KB free at
  the lowest point).
- **No float in the interrupt:** the FPU cannot be used from an interrupt on this chip; integer
  stepping is exact over any length.
- **Flash operations (experiments 3, 4 and 6):** with the GDMA and GPTimer interrupts cache-safe
  and the data in internal RAM, the interrupt fill survived NVS commits and 4 KB and 64 KB erases
  (floor 63 of 64). A fill in a task stalled for 35 to 163 ms during them, longer than the
  lookahead, and the ring ran dry. A task fill would need a ring of about 0.2 s, 320 KB or more,
  which does not fit beside the network stack.
- **E-stop:** from an IRAM-safe GPTimer interrupt, with its data in DRAM, the abort began 7 us
  after the request (17 us at most) and the last STEP edge came 2.6 us after the marker, about
  20 us in all, with a flash operation running at nearly every abort. From a task the delay was 80
  to 190 ms. A `constexpr` table read by the abort was `.rodata` in flash and reset the board with
  the cache off.
- **Position after an abort:** the position the ring has reached is recovered from the DMA
  descriptor within one step (one descriptor spans 1.3 steps at R).
- **Ring edges:** the stream must not end with STEP high (a 1 us pulse appears on the three
  lines) and DIR must be re-asserted at every restart; a restart put DIR at least 3.5 us before
  the first STEP.
- **At the driver (experiment 7A):** the three TMC2209 count every step (`MSCNT` equals the PCNT
  count at R and 2R, drivers disabled), the step lines show no crosstalk, and the UART beside the
  stream does not change the lookahead floor. The microstep resolution as wired is 1/8, 1/32 and
  1/64 for X, Y and Z.
- **With the motor of X (experiment 7B):** in out-and-back moves up to 18 revolutions and 720 rpm
  the driver's `MSCNT` equalled the PCNT in every phase and returned to its start after each pair,
  and an e-stop in a move left the driver's count equal to the steps emitted. The motor, loose and
  on a 12 V bench supply (24 V in the machine),
  stalled between 360 and 480 rpm in stealthChop at three currents and kept its position up to 720
  rpm in spreadCycle at 0.88 A (one run; 0.99 A stalled once near the end at 720 rpm).

## Decision

Step generation uses the LCD_CAM i80 peripheral fed by GDMA from a circular ring of 64 buffers of
1 KB at a 2 MHz step clock (a 2 us pulse is 4 ticks, 32.8 ms of lookahead), in internal RAM. The
ring is filled in the GDMA end-of-buffer interrupt on core 1 with integer arithmetic only, from
IRAM and internal RAM. The e-stop is requested from an IRAM-safe interrupt, not from a task. The rule of non-negotiable 2 is unchanged: no
internal flash write while the machine moves.

## Consequences

- The 2 MHz clock and 1 KB buffers fix the vocabulary of `motion`: one byte per 0.5 us tick, a
  buffer per 512 us, 64 buffers in flight.
- Everything reachable from the step interrupts, the e-stop included, is in IRAM and internal
  RAM, including constant tables (`DRAM_ATTR`). `CONFIG_GDMA_ISR_HANDLER_IN_IRAM`,
  `CONFIG_GDMA_CTRL_FUNC_IN_IRAM`, `CONFIG_GPTIMER_ISR_CACHE_SAFE` and the cache-safe flag on the
  GDMA channel are part of the design, and `tools/check_iram.py` (#38) checks the placement of the
  code and of the data it reads. Any other interrupt that must run during a flash operation, the
  TWAI one for example, needs the same treatment (experiment 6).
- The fill costs 0.23% of core 1 per 1,000 steps/s per axis on three axes: 30% is near 120,000
  steps/s, beyond the measured range. The ring and its descriptors use about 65 KB of internal
  RAM (the free heap fell by 67 KB when they were allocated).
- Position after an e-stop is known to one step, which is the input of the homing and probing
  decision (#32). The steps per millimetre differ per axis as wired (microstep 8, 32 and 64), so
  the machine configuration (#34) carries them per axis and `MSCNT` is the check that the driver
  saw the steps.
- The ring rules are tests of the generator: it never ends a stream with STEP high, it
  re-asserts DIR at every restart, and an abort leaves STEP low.
- Not decided: the default chopper mode of the drivers (spreadCycle held more speed than
  stealthChop with the motor loose; the steps the driver counted were exact in both, so the limit
  is not the generator); what the abort does to a pulse in
  progress (experiment 4 left 1 to 9 aborts per group with the last pulse cut short);
  whether the flash write gate stays a rule or becomes an enforced gate (#35).
- It depends on an undocumented use of the peripheral and on ESP-IDF 6.0.1. Revisit if an
  experiment with the motors fails, if the IDF changes the LCD_CAM or GDMA drivers, or if a rate
  beyond 110,000 steps/s per axis is needed.
