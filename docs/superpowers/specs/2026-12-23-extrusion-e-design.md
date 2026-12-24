# E in the plan and on the toolhead (#227, #229)

## Intent

The extruder moves in step with XYZ, from the `E` word of a line to the STEP pin of the toolhead.
It is the base the other rows of phase 6 are built on.

## Goals

- `M82`, `M83`, `G92 E`, a move with XYZ and E, and a move of E alone, with no step lost.
- The toolhead plays the E steps of the main board within a limit written in #229 before measuring.
- XYZ costs the step interrupt what it costs today.

## Non-goals

- Pressure advance (#230), the configuration of the extruder driver (#228), the stop paths beyond
  what the deadline of [extrusion](../../architecture/extrusion.md) §4 gives (#231).
- `M221`, `G10`/`G11`, jog of E from the web, any heater.
- The driver of the extruder stays disabled: #228 is what enables it.

## Approaches

| Approach              | Trade-off                                                                                      |
| --------------------- | ---------------------------------------------------------------------------------------------- |
| E as a fourth axis    | Reaches homing, configuration, web and the step lanes, and E would change the length of a path |
| E follows each block  | Planner and `motion` change; pause and brake apply to E with the same arithmetic. **Chosen**   |
| E computed separately | The planner stays, but the timing of a part exists twice and can diverge                       |

## Design of #227: the plan

**G-code.** The interpreter gives each move the E **delta** in mm. `M82`/`M83` are modes of the
source, like `G90`/`G91`. `G92 E` changes only what the interpreter reads as the current E. The
planner keeps no absolute E: it converts the delta to steps and carries the fraction of a step to
the next move, so nothing drifts over a long file and no `float` grows without bound.

**Planner.** A block carries the signed E steps as a fourth lane beside the three axes. E is not
part of the length or of the junction geometry of a move with XYZ.

- A move of E alone has the length `|E|` and takes the extruder limits. It starts and ends at rest.
- The extruder limits lower the speed and acceleration of a mixed move, by the share of E in it.
- At a junction, the speed is also held so that the E speed changes by no more than a configured
  jump.

**Configuration.** Three new values: maximum speed, maximum acceleration and maximum speed jump of
the extruder. The blob version changes, so the stored calibration is saved before either board is
flashed.

**Parts and pause.** `PartTiming` has the lane too, so `cutPart` and the brake treat E like an
axis. The step interrupt does not compute E steps; it only counts a buffer covered by a part with E
steps as not quiet, so that `idle()` stays false while E is still to be played.

**Sink.** The motion context computes the E step times from each prepared part and pushes them in
batches to `motion::IExtrusionSink`, which never blocks
([extrusion](../../architecture/extrusion.md) §5).

**Horizon.** E is handed to the sink no further than `CUT_FILLS` buffers past the one being
written, which is as far as a pause cannot cut. Nothing sent is ever recalled. The lead over the
play is then about 34 ms (computed from the constants), where the spike used 60 ms; #65 measures
whether it is enough.

Verified on the host with a sink that records: step counts and times for each form of move, pause
and resume, and a sliced file to its exact E count.

## Design of #229: the link and the toolhead

**Time.** Ported from the spike: `SYNC`, a new `FOLLOW_UP` with the main board's time at the end of
the transmission, a stamp at reception on the toolhead, and the estimator that feeds
`proto::TimeMap`. `hal::ICanBus` gains the two timestamps. The estimate and the segments are in
ticks of 0.5 us ([time](../../architecture/time.md) §1, #67).

**Start of a stream.** The main board reads its tick as the step output starts. The time of an E
step is that tick plus the tick of the step in the stream; both clocks come from the same PLL. The
first part of a stream starts after the prefilled ring, so its E is sent with the same lead.

**Frames.** `RESUME`, anchor, segment and heartbeat of
[extrusion](../../architecture/extrusion.md) §2, with identifiers below `SYNC` and `FOLLOW_UP`.
The encoder is a pure function in `proto`, within 5 us of the plan.

**Toolhead.** A segment queue and a player in `lib/`, pure and testable on the host, with a timer
seam in `hal/` that the STM32G0 implements with its step interrupt. The deadline of 20 ms stops the
pulses. A status frame reports the steps played, the stops and the late segments.

Verified on the host over the virtual CAN bus: the step times of the player against the plan.
Verified on the bench, after approval: the STEP of the extruder mirrored to the logic analyser
beside the STEP of the main board.

## Order

The plan of #227 comes first, complete and merged on the host alone, then that of #229.

## Left open

- What the machine does when the toolhead stops the extruder by its deadline or receives a segment
  too late: #231.
- The default values of the three extruder limits, the depth of the queue (32 in the spike) and the
  size of a batch: chosen in the plans, then measured (#65).
- `docs/architecture/extrusion.md`, `time.md`, `link.md` and `configuration.md` are corrected in
  the commits that change what they state. An ADR records that E follows the block.
