# Extrusion

How the steps of the extruder reach the toolhead. This document is the design as it is now; the
reasoning and the measurements are in [ADR 0006](../adr/0006-extruder-step-delivery.md) and the
[phase 0 report](../phases/00-spikes.md).

## 1. Who computes what

- The main board plans every step of the extruder, pressure advance included, in the same time as
  the XYZ steps. Pressure advance runs on the main board; the toolhead has no model of the
  extrusion and no state beyond its queue.
- The toolhead plays what it is given, against its own clock mapped to the main board's
  ([time](time.md) §3), and stops by itself when the stream stops (§4; `CLAUDE.md` rule 3).

## 2. The stream

Frames from the main board to the toolhead, one identifier each, in order of arbitration
priority below SYNC and FOLLOW_UP:

- **Anchor.** The main board tick (low 32 bits, 0.5 us, [time](time.md) §1) of a virtual previous
  step. A run starts with one, one follows every change of direction and a gap of more than 65,535
  ticks, and one comes at the first segment 100 ms after the last, so that rounding does not
  accumulate. It carries a flag that ends the run.
- **Segment.** The steps of a stretch in one 8-byte frame: an interval in ticks (16.12 fixed point,
  28 bits), the change of the interval per step (16 bits, in 2^(shift - 16) tick), the shift (4
  bits), the number of steps (up to 4,095) and the direction. Without the shift the change is at most
  half a tick a step, and an acceleration takes about a frame for each step. A segment ends where
  its steps no longer stay within 5 us of the plan.
- **Heartbeat.** A frame without steps, every 5 ms while a run is on, so that the deadline of §4
  does not expire in a long segment.
- **RESUME.** Clears a stop (§4). The main board sends one at the start of every run, before its
  first anchor. A stream that is running keeps its queue: the steps of the run before, sent ahead,
  are not yet all played.

One frame goes the other way, `StreamStopped`, with the reason of a stop the toolhead made (§4).

The main board sends each frame ahead of the first step it brings into play (60 ms in the spike); the
toolhead keeps a queue of segments (32), places each anchor on its clock with its current map and
plays the segments by integer arithmetic in the step interrupt. The step pulse is made by the
interrupt that also computes the next step.

## 3. Rates and loads

At 13,000 steps/s (1/16 microstep) the tables of the spike take 6 to 310 segment frames a second
(0.1% to 4.4% of the bus, the ripple profile the most), with the heartbeat at most about 7.6% in all.
The step interrupt takes 3.6% to 5.4% of the Cortex-M0+ and the FDCAN interrupt 0.2% to 0.7%.

## 4. Loss of the stream

Every frame of the stream moves a deadline of `L4_TIMEOUT_MS` (20 ms) ahead. If it expires the
toolhead stops pulsing, discards its queue and ignores the stream until a RESUME; the end-of-run
anchor takes the deadline off. A cable pulled, a silent main board and a restart of the main board
all end this way, 19.95 ms after the last frame the toolhead received, with no step of the old
queue played. The deadline is counted from the reception of the frame, by the task that handles
it, and enforced by an interrupt: a task that stalls stops the extruder.

The toolhead also stops, with the same effect, on a step due more than 100 us in the past, on a full
queue, on an anchor with no locked map and on an anchor or a segment with the driver not set up
([configuration](configuration.md) §5). Each of these and the deadline is told to the main board,
which stops a print that extrudes; an e-stop and a reset are reported on their own. A driver lost
after its setup also stops the extruder and is told, with a stream or without one
([configuration](configuration.md) §5).

## 5. The sink on the main board

- `motion` hands the extruder steps to `motion::IExtrusionSink`, owned by `motion` and implemented
  in `app` ([overview](overview.md) §2: `motion` and `proto` do not include each other).
- What crosses it is a batch of absolute step times with pressure advance already applied, not
  segments and not the velocity profile. `motion` knows neither the wire format nor the unit of a
  segment.
- The interface has three operations: push a batch of at most 32 step times of one direction, in
  ticks of the step stream, end a run (a pause, a restart or nothing left to play) and abort it,
  which the restart of the stream does and after which no step taken before is sent; a run it drops
  still sends its end. A push returns
  `Rejected` when there is no room and never blocks. No step is dropped for a sink that stays full:
  the motion waits for it, and a stream still moving then ends starved.
- The motion context computes the times from each prepared part and hands over none past where a
  pause asked at that moment would cut, so nothing sent is ever recalled
  ([ADR 0026](../adr/0026-e-follows-the-block.md)). The lead over the play is about 34 ms, and
  down to about 30 ms with a pressure advance.
- With a pressure advance `K` in the job, E follows the mean of `E + K * dE/dt` over 40 ms centred
  on each instant, weighted linearly to zero at the ends
  ([ADR 0027](../adr/0027-pressure-advance-window.md)). The term is of the moves with XY and a
  positive E. The steps are where that curve crosses them, found on samples 4 ms apart
  ([ADR 0028](../adr/0028-samples-of-the-advance.md)), no closer
  than the extruder can step. From the first such part to the end of the run every part goes through
  the window, and a stream that starts from rest starts 20 ms later. With `K` at 0 the steps are
  those of the parts.
- `app::ExtrusionStream` is the sink. The motion context only queues the steps: the CAN controller
  takes a frame from the core of the state task alone, so that task encodes, sends and keeps the
  heartbeat. Steps wait up to 10 ms to share a segment. The encoder is a pure function in `proto`,
  which owns the wire format and the replay both boards play it with.
- Tick 0 of the step stream is the instant the output started (`IStepOutput::startTick`), so the
  main board tick of a step is that plus its tick in the stream.
- A move with `E` is refused while the toolhead does not say its map is locked
  (`!! toolhead not synced`). A map lost while a move that carries `E` is under way stops the board,
  as a lost link does ([link §3](link.md)). Every stop of the step output stops the stream with it.
- The call is virtual once for a batch, not once for a step: the generator binds the sink at compile
  time inside its loop ([conventions](conventions.md) §5).

## 6. Not decided

- The depth of the queue of the toolhead against the lead and the heartbeat period, neither
  measured; a run longer than 11 s.
- A step pulse made by the timer in hardware.
- Whether a lead of 30 to 34 ms is enough against the 60 ms of the spike (#65).
