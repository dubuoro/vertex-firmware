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

- **Anchor.** The main board's time, in whole us (low 32 bits), of a virtual previous step. A run
  starts with one, and one follows every pause and about every 100 ms at the boundary of a
  segment, so that rounding does not accumulate (a long segment carries none: §5). It carries a flag
  that ends the run.
- **Segment.** The steps of a stretch in one 8-byte frame: an interval in ticks (16.12 fixed point),
  the change of the interval per step (2^-16 tick) and the number of steps (up to 4,095). A segment
  ends where its steps no longer stay within the tolerance of the plan (5 us in the tables).
- **Heartbeat.** A frame without steps, every 5 ms while a run is on, so that the deadline of §4
  does not expire in a long segment.
- **RESUME.** Clears a stop (§4). The main board sends one at the start of every run, before its
  first anchor.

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
queue played. The deadline is moved by a single store, not by a read-modify-write of a register
shared with the step interrupt.

## 5. Not decided

- The unit of the tick in the segments: the spike counts 1 us, [time](time.md) §1 fixes 0.5 us.
- The depth of the queue against the lead and the heartbeat period, neither measured; a bound on the
  duration of a segment, so that a resynchronising anchor comes at least every 100 ms; a run longer
  than 11 s.
- A step pulse made by the timer in hardware.
- The shape of `motion::IExtrusionSink` and the layer that encodes the segments: this document fixes
  what crosses the link, not the modules on either side.
