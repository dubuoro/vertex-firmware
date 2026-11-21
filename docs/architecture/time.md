# Time

Time is integer ticks ([CLAUDE.md](../../CLAUDE.md) rule 4). This document is the design as it
is now; the reasoning is in [ADR 0005](../adr/0005-time-base.md).

## 1. The tick

- One tick is 0.5 us (2 MHz), on both boards, independent of the step clock of the step generator.
  Changing the step clock does not change the type that every layer includes; the generator
  converts to its own clock in one place.
- The toolhead system clock is 8 MHz ([hardware](hardware.md)), so its tick is 4 clock cycles. The
  main board derives the tick from its own timer.
- The tick is a strong type in `core` ([conventions](conventions.md) §5).

## 2. Types and width

- `Tick` is an absolute time: a 64-bit count that does not wrap in practice (292,271 years at
  2 MHz).
- `Ticks` is a duration: 32 bits, about 35.8 minutes at most. A float absolute tick is wrong by up
  to 4,096 ticks after 8 hours, so the absolute tick and the start of a block are integer.
- An absolute time and a duration are distinct types: `Tick - Tick` is `Ticks`, `Tick + Ticks` is
  `Tick`, and adding two absolute times does not compile.
- A value relative to the start of a block may be 32-bit or float, provided a block is short in
  time (a cap of 5 mm restored 0.44 tick).

The width is provisional until the cost of 32 and 64-bit addition and comparison is measured on
both boards (§5).

## 3. The two clocks

- Each board counts its own ticks, free-running. No board adjusts its timer to the other.
- The main board is the reference. The toolhead holds a linear map from the main board time to its
  own, `main = (1 + skew) * toolhead + offset`, estimated from pairs of timestamps exchanged over
  CAN.
- The map is applied in `proto`, once for each batch of steps and not for each step. The skew is
  fixed point (parts per billion), not `float`, so the conversion does not accumulate error. It is
  anchored at a pair of timestamps and computed from it each time, and the skew is refused beyond
  1,000 ppm.
- The conversion is monotonic: the map changes smoothly, and a batch never sees time go backwards.
- The map is not a guarantee. It bounds the error of the commanded time against the executed one.
  With a SYNC every 100 ms the offset between a pin of each board stays within 4.75 us and its
  jitter within 4.9 us peak to peak over 670 s, and the skew between the crystals is +24 ppm
  (#19, [phase 0 report](../phases/00-spikes.md)); the toolhead's extruder steps stay within
  6.7 us of the plan ([extrusion](extrusion.md)). The 100 ms period is the only one measured.

## 4. If the measured error exceeds the criterion

In order, the cheapest first:

1. A hardware timestamp on the CAN frames, which removes most of the interrupt jitter. The FDCAN of
   the STM32G0 has a timestamp counter; whether the TWAI of the ESP32-S3 has one for reception is
   to be read in its manual.
2. A sync pulse on a GPIO, captured by both boards on their own counters.
3. A shared clock line from the main board, which removes the skew. It needs a wire that the
   toolhead cable may not have.

## 5. Not decided

- The width: 64-bit absolute with 32-bit durations is provisional. The alternative is a 32-bit
  tick with a wrap-safe comparison and a type without `operator<`, whose risk is a bug that shows
  only after 36 minutes. The cost on the STM32G0 and the cycles on the ESP32-S3 are not measured.
- A synchronisation period other than 100 ms, and the 0.5 us tick of §1 on the bench: the spike
  counted 1 us ticks on the toolhead, because its estimate is in us.
- The bound for re-locking after a persistent step of the offset: the estimator in the spike
  starts over after 8 consecutive outliers (fixed in `4edcd76`), a value that is an assumption
  until a run of outliers is measured on a healthy link (#50, #19).
- The drift between the crystals: -0.030 ppm, about 1.08 ms over ten hours, was measured on one
  clock and is not the skew between the two boards.
