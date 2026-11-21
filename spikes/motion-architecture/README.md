# Spike: motion architecture

Throwaway. It answers issue #20 (motion architecture) and feeds two related decisions: #32
(homing and probing with a pre-rendered step stream) and #33 (time base). Nothing here is
promoted to production code; the value is the measurements below. The step format, ring and
rates are fixed by the step-generation spike (#12, `docs/phases/00-spikes.md`): 2 MHz step clock,
STEP pulse 2 us, 64 x 1 KB ring of one byte per tick (32.8 ms), STEP on bits 0..2 and DIR on
bits 3..5, X/Y/Z, R = 40,000 steps/s per axis, 80 steps/mm (the assumption stated in #12).

Host only. The model contains no `double` and no heap; `double` appears only in the tests'
ideal reference (`test/test_motion/harness.*` and the test files), which is the yardstick, not
part of the model.

## Run

From this directory, in PowerShell (not Git Bash):

```none
C:\Users\edubu\.platformio\penv\Scripts\pio.exe test -e native
```

A full run takes about three minutes (the ten-hour simulation and the 2,500 abort trials
dominate). The environment variable `SPIKE_TESTS` (for example `AB`) selects questions while
developing. Every measurement is printed as a `MEASURE` line; run with `-vv` to see them. Strict
flags (`-fno-exceptions -fno-rtti -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion
-Wsign-conversion -Werror`, C++17) are applied to C++ only by `flags.py`, because PlatformIO's
`build_flags` also reach the C of Unity.

Final result of the run that produced these numbers: `10 test cases: 10 succeeded`.

## Structure

```text
src/planner.*        Planner: fixed queue (256), junction deviation, backward + forward passes
src/part_timing.*    Position as a function of time per block part, inverted to step times
                     (closed form per phase); float and integer (Q32 fixed point) variants
src/generator.*      Generator: fill(buffer, 1 KB) as a refill callback; window of parts, DIR
                     scheduling, pause / resume / abort
src/ring_sink.*      Fake ring: N x 1 KB committed ahead, recorded for decoding, abortAt()
src/motion_model.*   Planner + generator + ring wired together, with pause, resume, abort
src/shaper.*         Stand-in two-impulse shaper (question E, not a real shaper)
src/extrusion_sketch.h  Three candidate extrusion-sink shapes, sizes static_asserted
test/test_motion/    One file per question (test_a .. test_f), harness, decoder, ideal
```

Seams under study: `Planner::pop` (planner to generator, speeds fixed at pop) and
`Generator::fill` (generator to ring, bytes written are committed).

Modelling choices:

- Cornering is junction deviation (Grbl form, 0.05 mm): one angle, one square root and one
  divide per block, no per-axis jerk table, high speed through the small angles of a polyline
  that approximates a curve and zero at a reversal.
- Acceleration 5,000 mm/s^2, planner queue 256 blocks, generator window 16 parts (`WINDOW_PARTS`), so the planner uses at most `Planner::MAX_DEPTH` = 240. Measured in `docs/phases/00-spikes.md` (#63): 9 parts needed at this acceleration, 22 at the rate limit with 100,000 mm/s^2.
- Step time of step k is `stepTick(part, axis, k)`: closed form in the accel, cruise and decel
  phase (a square root in accel and decel, a multiply in cruise). Timeline is an integer tick
  plus a Q32 fraction that is carried across parts.
- The structure assumes the **float fill in a task** with an integer tick base. The integer
  fill is provided because the FPU cannot be used in an interrupt on the ESP32-S3; whether it
  is needed is a decision below.
- A pause replans from the first tick that can still be changed (the end of the committed
  ring), decelerates along the path, holds the rest of the queue and resumes from zero speed.

## Findings

Measured means printed by a test in this spike. Inferred means a reading of why; it was not
isolated by a test.

### A. Exactness (criterion 1 of #20)

Measured. Float fill and integer fill, five paths. Counts are exact on every axis, the final
position equals the command, and there is no late step, spacing violation, DIR setup or hold
violation and no pulse of the wrong width in any case.

| Path (feed)                             | Parts | Steps X/Y/Z       | Worst error, float | Worst error, integer |
| --------------------------------------- | ----- | ----------------- | ------------------ | -------------------- |
| square 50 mm (200 mm/s)                 | 4     | 8000/8000/0       | 0.538 t (0.269 us) | 0.556 t (0.278 us)   |
| circle r 20 mm, 120 segments (150)      | 120   | 6400/6400/0       | 0.509 t            | 0.507 t              |
| curve, 600 x 0.1 mm segments (200)      | 600   | 4800/2985/0       | 0.501 t            | 0.501 t              |
| long, 300 mm on X (100)                 | 1     | 24000/0/0         | 0.680 t (0.340 us) | 0.498 t              |
| composite with arc, Z and E (150)       | 29    | 9600/9600/320     | 0.561 t            | 0.543 t              |

"t" is a tick (0.5 us). Worst error is against the ideal on the cumulative timeline, in
`double`. All are under the 1-tick criterion; the test asserts it.

Where the error comes from:

- Quantisation to a whole tick: 0.5 tick is the floor, and it is what the integer fill, the
  circle and the curve show (measured).
- Float precision over a long move: the float fill on the 3 s long move reaches 0.680 against
  0.498 for the integer fill (measured). Question D shows this growing with move duration.
- Accumulation across blocks: the worst error "local" to each part is within 0.03 tick of the
  cumulative one for the short paths (measured), so no visible accumulation over 600 parts.
  Over ten hours it does accumulate (question D).

Implies: 1 tick is met for ordinary paths in both variants. It is not met for a single move
of several seconds in float (D). Open: the criterion was proposed in #20 and not yet confirmed.

### B. Pause and resume (criterion 4 of #20)

Measured. 100 pseudo-random request points (fixed seed 12345) across the composite path at
150 mm/s (1.557 s, 29 parts), each followed by a pause, a hold at rest, a resume and a run to
the end. In all 200 trials (two deceleration settings) the decoded step count and the final
position equal the uninterrupted run exactly; no late step, spacing or DIR violation. In one
trial per setting the path was already ending (nothing to pause).

| Pause deceleration | Request to last step, max (mean) | Committed ring part, max | Deceleration part, max |
| ------------------ | -------------------------------- | ------------------------ | ---------------------- |
| 5,000 mm/s^2       | 62.26 ms (59.27), 7.16 mm        | 32.77 ms, 4.91 mm        | 29.78 ms, 2.26 mm      |
| 2,500 mm/s^2       | 92.33 ms (86.93), 9.41 mm        | 32.77 ms, 4.91 mm        | 59.66 ms, 4.51 mm      |

Highest speed at the hold tick: 150.0 mm/s. The committed ring cannot be recalled, so the stop
starts at the end of it: 32.77 ms is the full 64 buffers, and at 150 mm/s that is 4.91 mm.
The deceleration after it is v / a (30 ms at 5,000), and is the only part a design can tune.

What "pause" can therefore promise (inferred from the above): a stop with an exact position
and a resumable path, no sooner than the committed ring plus v / a after the request;
roughly 62 ms and 7 mm at 150 mm/s with deceleration equal to the acceleration. A shorter
ring would shorten the first part (C iii). Open: the stated distance for the criterion; whether
a pause may use a harder deceleration than the print acceleration.

### C. Abort and position recovery (#32)

Measured. 2,500 abort trials at arbitrary ticks, 1,080 of them inside a STEP pulse: in none did
the reported position differ from the count of rising edges decoded from the emitted bytes, and
the stream never ended with STEP high. To keep that rule an abort inside a pulse is extended to
finish the pulse: at most 5 ticks (2.50 us) (extension by offset after the rising edge
0/1/2/3/4: 5/5/4/3/2 ticks). The position is recoverable from the stream position alone.

Homing overshoot, single axis, trigger at a random tick, steps and mm past the trigger
(maximum over the trials; 80 steps/mm). (i) the stream runs out its committed ring; (i') the
same plus a controlled deceleration at 5,000 mm/s^2 from the end of the ring; (ii) an
immediate abort 100 us (200 ticks) after the trigger.

| Speed (steps/s) | Ring N buffers (ms) | (i) run out        | (i') run out + decel | (ii) abort at +100 us |
| --------------- | ------------------- | ------------------ | -------------------- | --------------------- |
| 10 mm/s (800)   | 64 (32.77)          | 27 steps, 0.338 mm | 28, 0.350 mm         | 1 step, 0.0125 mm     |
| 10 mm/s         | 16 (8.19)           | 7, 0.088 mm        | 8, 0.100 mm          | 1, 0.0125 mm          |
| 10 mm/s         | 4 (2.05)            | 2, 0.025 mm        | 3, 0.038 mm          | 1, 0.0125 mm          |
| 10 mm/s         | 1 (0.51)            | 1, 0.013 mm        | 2, 0.025 mm          | 1, 0.0125 mm          |
| 25 mm/s (2,000) | 64 (32.77)          | 66, 0.825 mm       | 71, 0.888 mm         | 1, 0.0125 mm          |
| 25 mm/s         | 32 (16.38)          | 33, 0.413 mm       | 38, 0.475 mm         | 1, 0.0125 mm          |
| 25 mm/s         | 16 (8.19)           | 17, 0.213 mm       | 22, 0.275 mm         | 1, 0.0125 mm          |
| 25 mm/s         | 4 (2.05)            | 5, 0.062 mm        | 10, 0.125 mm         | 1, 0.0125 mm          |
| 25 mm/s         | 1 (0.51)            | 2, 0.025 mm        | 7, 0.088 mm          | 1, 0.0125 mm          |
| 50 mm/s (4,000) | 64 (32.77)          | 132, 1.650 mm      | 152, 1.900 mm        | 1, 0.0125 mm          |
| 50 mm/s         | 32 (16.38)          | 66, 0.825 mm       | 86, 1.075 mm         | 1, 0.0125 mm          |
| 50 mm/s         | 1 (0.51)            | 3, 0.038 mm        | 23, 0.288 mm         | 1, 0.0125 mm          |

Rows for N = 2, 8 (and N = 16 / 4 / 2 / 8 at the other speeds) were run and are in the test
output; the table shows a selection. (ii) is independent of N and of the ring.

Reading: (i) is close to speed x ring time (32.77 ms x 4,000 steps/s = 131 steps) and is
unusable at 50 mm/s with the full ring (1.65 mm). (ii) is bounded by trigger latency, and its
cost is that the machine stops dead without a deceleration (not measured: mechanical effect).
(iii) the short ring scales (i) with N but, with the deceleration of (i'), the stop distance
grows again for small N at high speed, because the deceleration then has to fit in a short
committed window. What a short ring costs in refill margin is not measured here: the lookahead
floor measured in #12 is 63 of 64 (32.3 ms) with load; a short ring needs the refill to meet a
deadline of N x 0.512 ms, and #12 measured 14 of 64 buffers (7.2 ms) under an NVS write.
This is evidence for the decision in #32; no option is chosen.

Sweep of the short ring with a homing deceleration higher than the print acceleration
(`SPIKE_TESTS=C`, `testCHomingSweep`, 24 triggers for each cell, 100 us of latency). Run out of the
ring, then a controlled deceleration, maximum overshoot in mm:

| Ring N (ms) | 10 mm/s at 5k / 10k / 20k | 25 mm/s at 5k / 10k / 20k | 50 mm/s at 5k / 10k / 20k |
| ----------- | ------------------------- | ------------------------- | ------------------------- |
| 16 (8.19)   | 0.100 / 0.087 / 0.087     | 0.275 / 0.237 / 0.225     | 0.662 / 0.537 / 0.475     |
| 8 (4.10)    | 0.062 / 0.050 / 0.050     | 0.175 / 0.138 / 0.125     | 0.463 / 0.338 / 0.275     |
| 4 (2.05)    | 0.037 / 0.037 / 0.025     | 0.125 / 0.087 / 0.075     | 0.362 / 0.237 / 0.175     |
| 2 (1.02)    | 0.025 / 0.025 / 0.025     | 0.100 / 0.062 / 0.050     | 0.312 / 0.188 / 0.125     |
| 1 (0.51)    | 0.025 / 0.013 / 0.013     | 0.087 / 0.050 / 0.037     | 0.287 / 0.163 / 0.100     |

- The overshoot follows `v * N * 0.512 ms + v^2 / (2a)`: estimated 0.35 mm and 0.16 mm for N = 4
  at 50 mm/s with 5,000 and 20,000 mm/s^2, measured 0.362 and 0.175.
- Above a few mm/s the deceleration distance sets the floor, not the ring: raising the deceleration
  four times cuts the overshoot at N = 4 and 50 mm/s from 0.362 to 0.175 mm.
- Not modelled: whether a ring of N buffers is refilled in time under load (the model has no
  timing), the behaviour of an underrun, and the mechanical effect of a homing deceleration above
  the print acceleration.

### D. Float accuracy over time (#33)

Measured. Time is an integer tick count; `float` maths on segment-relative time.

| Move                              | Fill     | Single block         | Capped 5 mm blocks    |
| --------------------------------- | -------- | -------------------- | --------------------- |
| 300 mm at 20 mm/s (15.00 s)       | float    | 3.44 t (NOT 1 tick)  | 0.44 t                |
| 300 mm at 20 mm/s                 | integer  | 3.03 t (NOT 1 tick)  | 0.44 t                |
| 300 mm at 500 mm/s (0.70 s)       | float    | 0.57 t               | 0.51 t                |
| 300 mm at 500 mm/s                | integer  | 0.50 t               | 0.50 t                |
| 299.9375 mm at 19.37 mm/s (15.49) | float    | 2.95 t (NOT)         | 1.37 t (NOT)          |
| 299.9375 mm at 19.37 mm/s         | integer  | 2.95 t (NOT)         | 1.38 t (NOT)          |
| 299.9375 mm at 487.3 mm/s         | both     | 0.55 / 0.58 t        | 0.52 / 0.51 t         |
| 100 mm at 5 mm/s (20.00 s)        | float    | 4.00 t (NOT 1 tick)  | 0.00 t                |
| 100 mm at 5 mm/s                  | integer  | 4.00 t (NOT 1 tick)  | 0.00 t                |

The 1-tick criterion is not met for one 15 s block in either variant. The error grows with the
time inside the block: 0.44 tick in the first second and 3.44 in the last (measured). The test
asserts only that the error stays under 0.5 tick plus two float roundings (2^-24 relative) of
the block duration; the 1-tick result is reported, not asserted.

The 20 s block (#55) gives the same 4.00 ticks in float and in integer, so the float step time
is not what limits it: float resolution at 20 s is 1.9 us (3.8 ticks), and both variants take
their block times (`ta`, `tc`, `td`, in ticks) in float. The comparison of the two fills does not depend on
the block length. No block of any case has a spacing violation or a late step (the smallest gap
is 50 ticks at 500 mm/s, 4,998 at 5 mm/s: a long block is a slow one, so jitter of a few ticks
cannot reach the 5-tick pulse spacing); the test asserts both. A block cap of 5 mm brings it
to 0.00 tick at 5 mm/s and 1.37 at 19.37 mm/s (still over 1).

Ten hours of simulated blocks (88,269 blocks, 32.8 million steps, end tick 72,000,140,053,
that is 16.8 x 2^32): worst edge error inside a block 0.543 tick (float) and 0.553 (integer);
measured against the cumulative double-precision timeline the worst is 2,152.7 ticks, all of it
timeline drift (-2,152.2 ticks at the end, -0.030 ppm, about 1.08 ms over ten hours).
A float holding the absolute tick would be wrong by up to 256 / 512 / 2,048 / 2,048 / 4,096
ticks in hours <1 / 1-2 / 2-5 / 5-8 / 8-10 (measured by rounding the true tick to float).
A 32-bit tick counter at 2 MHz wraps after 2,147.5 s (35.8 min); a 64-bit one after 292,271 years.

What must be integer, inferred from these numbers: the absolute tick and the block start
(here a 64-bit tick plus a Q32 fraction); what may be float: anything relative to the block
start, provided a block is short in time (a cap of 5 mm, 0.25 s at 20 mm/s, restored 0.44 tick).
The drift of -0.03 ppm comes from block durations that are computed in float and then rounded
(inferred, not isolated by a test); it is harmless inside the board but is a real offset against
a second board's clock over ten hours, which is a question for #33 (the model has no second
clock). Where 64-bit arithmetic appears: per buffer, the tick bookkeeping; per step, one 64-bit
add (the "other 1.0" in F for the float fill, and the 64-bit multiplies and square root in the
integer fill). Open: block cap versus a 1-tick criterion; the tick width (decisions below).

### E. Room for input shaping and pressure advance

Measured. The stand-in shaper is `p_s(t) = 0.5 p(t) + 0.5 p(t - 8 ms)`. It takes the same list
of parts the unshaped generator takes (`shapedStepTicks(parts, ...)`): the planner interface
did not change.

| Case                       | Steps (expected) | Monotone | Min gap   | Last edge after unshaped | Parts kept |
| -------------------------- | ---------------- | -------- | --------- | ------------------------ | ---------- |
| stair, 4 blocks, X         | 4800 (4800)      | yes      | 249 ticks | 16,000 ticks (delay)     | 2          |
| stair, 4 blocks, Y         | 3200 (3200)      | yes      | 250 ticks | 15,958 ticks             | 2          |
| 0.1 mm segments, X         | 1697 (1697)      | yes      | 96 ticks  | 15,997 ticks             | 32         |
| 0.1 mm segments, Y         | 1697 (1697)      | yes      | 96 ticks  | 15,997 ticks             | 32         |

Extra lookahead: the delay itself, 16,000 ticks = 8.0 ms = 15.6 buffers, plus the parts that
cover it (2 for long blocks, 32 for 0.1 mm segments at the test speed). Exactness: the step count
at the end of the move is exact in every case. Cost of this stand-in: 19 to 22 position
evaluations and 8.6 to 10.1 bisection iterations per step (bisection is the stand-in's choice,
not a proposal). The stand-in handles one direction per axis only (not built for reversals).
Not measured: a real shaper (ZV, MZV, EI), shaper delay at the resonances of the real machine.

Pressure advance (K = 0.04 s, an assumption), composite path, 3,539 E steps: with the block
profile the PA term reaches up to 96.7 E steps in flight and ends at 0.000 (the move stops, so
the total stays exact). With E step counts only (linear interpolation) the position differs by
up to 31.8 E steps and the PA term by up to 90.2 steps; a step of up to 5.41 appears in the PA
term at a junction from E-step rounding. So the extruder side needs the velocity profile (entry,
peak, exit speed and the three phase durations), not only E steps.

Candidate extrusion-sink shapes (`src/extrusion_sketch.h`), sizes `static_assert`ed:

```cpp
// A: E steps per block. No profile: the toolhead can only interpolate linearly.
struct ExtrusionSegmentA { uint32_t start_tick; int32_t e_steps; uint32_t duration_ticks; };  // 12 B

// B: the profile too; the toolhead integrates and applies pressure advance itself.
struct ExtrusionSegmentB {
    uint32_t start_tick; int32_t e_steps;
    uint32_t t_acc_ticks, t_cru_ticks, t_dec_ticks;
    float v_in_e, v_pk_e, v_out_e;                                                          // 32 B
};

// C: the main board applies PA and sends corrected E steps per fixed interval (1 ms here).
struct ExtrusionSampleC { int8_t e_steps; };                                                // 1 B
```

Link cost at 500 mm/s (measured as counts times size, not link time):

| Segment length | Blocks/s | A (12 B)     | B (32 B)      | C (1 B x 1,000/s) |
| -------------- | -------- | ------------ | ------------- | ----------------- |
| 0.1 mm         | 5,000    | 60,000 B/s   | 160,000 B/s   | 1,000 B/s         |
| 1 mm           | 500      | 6,000 B/s    | 16,000 B/s    | 1,000 B/s         |
| 2.5 mm         | 200      | 2,400 B/s    | 6,400 B/s     | 1,000 B/s         |

Framing, CAN-FD payload limits and where the shared time base enters are not counted: #19
decides. Implies: A cannot do pressure advance; B puts it on the toolhead at a link cost that
grows with block rate; C puts it on the main board at a fixed rate but needs a fixed-interval
stream and a toolhead that cannot recompute it.

### F. Cost

Host timings are not reported. Operation counts, hand-placed counters next to each operation.

Per step, fill (a 200 mm move at 400 mm/s, rest to rest):

| Phase  | Float fill: mul/add, div, sqrt, int64 other | Integer fill: int64 mul, int64 other, isqrt |
| ------ | ------------------------------------------- | ------------------------------------------- |
| accel  | 7, 0, 1, 1                                  | 2, 6, 1                                     |
| cruise | 6, 0, 0, 1                                  | 1, 4, 0                                     |
| decel  | 9, 0, 1, 1                                  | 2, 7, 1                                     |

Per part setup (float in both variants, runs in a task): 84 mul/add and 16 divides for one
active axis on a cruise part, plus a square root for a triangle, and 2 x (33 mul/add + 3
divides) for each additional active axis.

Per buffer (average over buffers that carried steps):

| Workload                                    | Fill    | Steps | Parts | mul/add | div  | sqrt | int64 mul | int64 other | isqrt |
| ------------------------------------------- | ------- | ----- | ----- | ------- | ---- | ---- | --------- | ----------- | ----- |
| 300 mm on X, Y, Z at R                      | float   | 48.2  | 0.00  | 317     | 0    | 13.9 | 0         | 150         | 0     |
| 300 mm on X, Y, Z at R                      | integer | 48.2  | 0.00  | 0       | 0    | 0    | 62        | 329         | 13.9  |
| 0.1 mm segments, 400 mm/s, X and Y          | float   | 15.6  | 1.38  | 272     | 26.1 | 8.3  | 0         | 56          | 0     |
| 0.1 mm segments, 400 mm/s, X and Y          | integer | 15.6  | 1.38  | 161     | 26.1 | 0    | 24        | 124         | 8.3   |

Each buffer also writes 1,024 clear bytes plus one pulse (4 bytes) per step. The 48.2 steps
per buffer is an average over all buffers with steps including the ramps, not the plateau rate.
The integer fill needs no FPU in the fill but spends 64-bit multiplies and a 64-bit square
root (about 32 iterations) per accel/decel step; the segments case still divides 26 times per
buffer in setup, which stays float and so must run in a task in both variants.

Planner cost per added block, steady state, 0.1 mm collinear blocks fed at 500 mm/s with one
block popped per block added, as a function of queue depth (the planner recalculates the whole
queue on every add):

| Depth | Speed reached (ceiling) | Block visits per add | mul/add | div | sqrt | Core share at 5,000 blocks/s, 20 / 40 / 80 cycles per visit |
| ----- | ----------------------- | -------------------- | ------- | --- | ---- | ----------------------------------------------------------- |
| 8     | 83.7 (89.4) mm/s        | 14                   | 59      | 4   | 3    | 0.6 / 1.2 / 2.3 %                                           |
| 16    | 122.5 (126.5)           | 30                   | 123     | 4   | 3    | 1.2 / 2.5 / 5.0 %                                           |
| 32    | 176.1 (178.9)           | 62                   | 251     | 4   | 3    | 2.6 / 5.2 / 10.3 %                                          |
| 64    | 251.0 (253.0)           | 126                  | 507     | 4   | 3    | 5.2 / 10.5 / 21.0 %                                         |
| 128   | 356.4 (357.8)           | 254                  | 1,019   | 4   | 3    | 10.6 / 21.2 / 42.3 %                                        |
| 256   | 500.0 (506.0)           | 510                  | 2,043   | 4   | 3    | 21.2 / 42.5 / 85.0 %                                        |

Cycles per visit are assumed (20, 40, 80), not measured; the shares are arithmetic on the
visit counts. The speed ceiling is sqrt(2 a depth L): reaching 500 mm/s on 0.1 mm segments at
5,000 mm/s^2 needs a queue of about 250 blocks, and the visits per add grow linearly with depth
(about 2 x depth), so the planner becomes the bottleneck at that depth in the full-recalculation
form used here: 85 % of a core at 80 cycles per visit, against the 30 % of one core for the
whole motion path in #12's criterion 6. Block shape that does it: 0.1 mm collinear blocks at
5,000 blocks/s with depth 256. Open: an incremental planner (stop walking when entry speeds
stop changing) would cut the visits; it is not built or measured. Planner cost on the ESP32
itself is not measured.

## Decisions this evidence feeds

For decision; none of them is chosen here.

1. **Pause semantics.** (a) Pause at the end of the committed ring then decelerate: exact,
   62 ms and 7.2 mm worst at 150 mm/s and 5,000 mm/s^2 (B). (b) The same with a gentler
   deceleration: 92 ms and 9.4 mm at 2,500 (B). (c) Block-boundary pause: not built, not
   measured. A shorter ring lowers the 32.8 ms committed part (C iii) at the cost of a refill
   deadline of N x 0.512 ms.
2. **Homing mode (#32).** Run-out of the full ring: 0.34 / 0.83 / 1.65 mm at 10 / 25 / 50 mm/s.
   Short ring of N buffers: scales linearly (N = 4: 0.025 / 0.062 mm at 10 / 25 mm/s run-out
   only; with a deceleration 0.038 / 0.125 mm). Immediate abort at 100 us latency: 1 step
   (0.0125 mm) at all three speeds, position exact from the stream (C), at the cost of a stop
   with no deceleration (mechanical effect not measured) and a restart of the stream.
3. **Integer versus float fill.** Both are exact to the same order (A). Float: 6 to 9 FPU
   operations per step, runs in a task only. Integer: 1 to 2 64-bit multiplies, 4 to 7 other
   64-bit operations and a 64-bit square root on accel/decel steps, can run in the
   interrupt. Setup (16 divides per part) stays float either way. ESP32 cycle costs not
   measured here (#12 measured the fill load, 11.8 % at R, with its own generator).
4. **Tick width (#33).** 32-bit wraps in 35.8 min, so a 32-bit absolute tick needs a
   wrap-aware comparison everywhere; 64-bit costs a 64-bit add per block or buffer and per step
   in the float fill (D). A float absolute tick is wrong by up to 4,096 ticks after eight hours
   (D), so the absolute value and block start must be integer. Block length in time must be
   bounded (a cap) if 1 tick is the criterion (D).
5. **Extrusion sink shape (#19 decides the link).** A: 12 B per block, no pressure advance. B:
   32 B per block (160,000 B/s at 0.1 mm segments and 500 mm/s), pressure advance on the
   toolhead. C: 1 B per 1 ms interval (1,000 B/s), pressure advance on the main board (E).

## Known limits and not measured

- No ESP32 timing: only operation counts. Cycle costs per operation are not measured.
- Shaper: one direction per axis, stand-in filter only.
- Pause: block-boundary pause and a pause in the middle of an abort are not built.
- Ten-hour test is a simulated sequence of random moves, with no real clock.
- Extruder step rate, E steps per mm (400) and the PA constant K are assumptions.
