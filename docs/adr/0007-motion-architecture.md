# 0007. Motion: an incremental planner, a generator fed by a window of parts, and a pause in mid-block

Status: Proposed
Date: 2026-11-21
Related: #20, #32, #33, #63, #12, [ADR 0002](0002-step-generation.md),
[ADR 0005](0005-time-base.md), [ADR 0006](0006-extruder-step-delivery.md),
[phase 0 report](../phases/00-spikes.md)

## Context

`motion` is built in phase 2 on the step generator of ADR 0002: a ring of 64 buffers of 1 KB at
2 MHz, 32.8 ms of steps committed ahead of the DMA that cannot be recalled. The shape of the planner
and the generator, how a pause and a homing stop work against that ring, and how pressure advance
and a shaper fit, are fixed here before phase 2. The spike (`spikes/motion-architecture`) is a host
model with no `double` and no heap; its numbers are of the model, and the cost in cycles on the
ESP32-S3 is not measured.

Measured on the host (phase 0 report, questions A to F, H):

- Exactness: every step is emitted and the final position equals the command in every path. The
  worst error against the ideal is 0.50 to 0.56 tick for ordinary paths, and 0.68 tick for float
  on a single move of 3 s. A block cap of 5 mm restores 0.44 tick, and a float absolute tick is
  wrong by up to 4,096 ticks after 8 hours (ADR 0005).
- Window of parts (#63): 9 parts are needed at 5,000 mm/s^2, 15 at 20,000 and 22 at the rate limit
  of 40,000 steps/s with 100,000 mm/s^2. A window that is too small delays the move and drops no
  step.
- Planner: a full backward pass visits 432 blocks per added block at a depth of 240 on random
  paths and 478 on collinear 0.1 mm blocks (80% of a core at 80 cycles a visit, assumed). The
  incremental pass visits 5 on random paths, equal to the full pass bit for bit in 3,138,821 entry
  speeds, and does not improve the collinear case. A pass every 16 adds visits 29.6 blocks, 4.9% of
  a core on the same assumption, and the speed reached falls by 2%.
- Pause: stopping at the end of the committed ring and decelerating at 5,000 mm/s^2 takes at most
  62.3 ms and 7.2 mm at 150 mm/s, over 100 random points, with the step count and position of the
  resumed run exact. A pause at a block boundary takes 2,433.7 ms and 58.6 mm for an unsplit block,
  and 133.6 ms and 9.1 mm with blocks of 2 mm.
- Homing: an abort 100 us after the trigger overshoots by 1 step (0.0125 mm) at 10, 25 and 50 mm/s.
  A short window of 3 buffers held for 30 s under network load on the board with the count exact,
  and one of 2 or 1 did not. With a deceleration the overshoot is 0.13 to 0.36 mm at 50 mm/s
  (host).
- Shaper: ZV, MZV and EI add 10.1, 15.1 and 20.1 ms of lookahead and 22 to 33 position evaluations
  a step, with the step count exact. The effect on vibration is not measured.

Alternatives considered:

- **Recalculate the whole queue on every add:** simple, but 80% of a core in the collinear case.
- **Pause at a block boundary:** an exact stop on a block end, but it takes seconds for a long
  block, and short blocks cost one planner block for every 2 mm of path.
- **A homing mode with a short window and a deceleration:** gentler on the mechanics, but a new mode
  in the generator and a refill margin of 1.5 ms that was held for 30 s only.
- **One call to the extrusion sink for each step:** 13,000 virtual calls a second through a seam.

## Decision

The planner is a fixed queue of 256 blocks with junction deviation, the speeds of a block fixed at
the moment it is popped by the generator, and an incremental backward pass that stops at the first
block whose entry speed cannot change; the passes may run every K adds. The generator fills a
buffer on the ring's refill, from a window of parts (16), with the step time in closed form per
phase on an absolute integer tick (ADR 0005) and a fraction carried across parts, and a cap on the
length of a block. A pause starts decelerating at the end of the committed ring at `pause_decel`
(5,000 mm/s^2, a machine parameter) and holds the rest of the block for the resume, from zero
speed. Homing is in two passes and the stream stops on a trigger by the abort of the e-stop; there
is no sensorless homing. The extruder steps leave `motion` as a batch of absolute step times with
pressure advance applied, through `motion::IExtrusionSink`, and the encoder is in `proto`
([extrusion](../architecture/extrusion.md) §5). A shaper is not implemented; the generator
evaluates the position as a function of time per axis, so a shaper is a convolution of it.

## Consequences

- A pause is exact in count and position and starts no sooner than the committed ring (32.8 ms)
  plus v / a after the request. A shorter ring would shorten it, and the window for homing was
  measured down to 3 buffers.
- The planner is cheap where junctions cap the speed and costs the same as a full pass on a long
  collinear run of short blocks, which a pass every K adds bounds at a small loss of speed.
- The abort stops the machine without a deceleration at the trigger, in both passes of the homing,
  at a cost that was not measured on the mechanics; a window with a deceleration stays an option
  until it is.
- A shaper costs lookahead (10 to 20 ms) and position evaluations a step, which the fill must carry;
  the structure leaves room and its cost on the ESP32-S3 is not measured.
- `motion` knows neither the wire format of the extruder nor the unit of its segments.
- Open: whether the fill is integer or float (float runs in a task, integer can run in the
  interrupt; neither was measured in cycles on the ESP32-S3), the value of K and the depth of the
  queue, the cap on the length of a block (5 mm restored 0.44 tick), the cost of the planner and
  the generator at R on three axes against the 30% of one core of #12, the mechanical effect of a
  pause deceleration other than 5,000 mm/s^2 and of the dead stop, and the effect of a shaper on
  vibration. Revisit if the cost on the ESP32-S3 exceeds its budget, if the dead stop damages the
  mechanics, or if the fill in a task does not survive a flash operation.
