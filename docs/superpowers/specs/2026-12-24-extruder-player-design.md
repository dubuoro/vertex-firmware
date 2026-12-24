# Extruder player: design (#229, slice 3)

## Intent

The toolhead plays the segments the main board sends, and a stop it makes by itself stops the print.
It completes [the stream design](2026-12-23-extruder-stream-design.md), slice 3, and keeps to
[extrusion](../../architecture/extrusion.md) §2 and §4.

## Goals and non-goals

- Goals: the queue of 32 segments, the integer playback and the 20 ms deadline; the report of a stop
  to the main board; STEP on PD0 and DIR on PD1.
- Not here: the driver configuration (#228), so the driver stays disabled; the proof of every stop
  path on the bench (#231); the ten minute run (#65); a pulse made by the timer in hardware (#66).

## Approaches

For the step interrupt:

- **The interrupt asks the player for the next instant** (chosen): the logic is in `lib/toolhead`
  and is tested on the host; the STM32 code only drives the pins and the compare channels.
- The state task fills a list of instants that the interrupt consumes: a shorter interrupt, but RAM
  in proportion to the step rate. Rejected.

For a stop the toolhead makes while the link is up:

- **A frame to the main board, which stops the print** (chosen).
- Only a count and a console notice: the print goes on without extrusion. Rejected.
- Left to #231: the failure stays silent until then. Rejected.

## Player

- Frames of the stream are handled by the state task, not by the FDCAN interrupt. The deadline is
  counted from the reception stamp of the frame and enforced by a compare channel of TIM2, so a
  stalled state task stops the extruder.
- TIM2 counts ticks of 0.5 us, the unit of a segment. An anchor is placed on it with the map in
  force and resets the phase; the end-of-run anchor takes the deadline off.
- RESUME clears a stop. A stream that is running keeps its queue: emptying it would lose the steps of
  the run before, sent up to 34 ms ahead.
- The deadline, a latched e-stop and a reset stop the pulses and empty the queue.

## Report of a stop

- A new message, toolhead to main board, one byte of reason: deadline, late step, queue full, map
  not locked. An e-stop and a reset are reported already and do not send it. It is owed until the
  controller takes it.
- The main board stops as for a lost map (#237) when the report arrives with a move that carries `E`
  under way, and says `!! toolhead stopped the extruder`; at any other time it only says it.
- Every path of the main board that drops a run either sends its end or is itself a stop, so that no
  ordinary restart is reported.

## Calls of the design

- A step found more than 100 us in the past when it is due to be programmed stops the stream (late
  step); less than that, it is made at once. To be checked on the bench.
- Identifiers and the signatures of the `hal` step timer are left to the plan.

## Verification

- Host: the step instants of the toolhead against the plan over the virtual bus; each reason of a
  stop; RESUME after a stop; the reaction of the main board.
- Bench, after approval, no filament, driver disabled: a mirror of the extruder STEP on PB4 (bench
  image only) beside the STEP of the main board. The limit of the skew is 100 us, the value of ADR
  0006, and is written in #229 before it is measured. The longest pass of the state task is
  measured, against the 20 ms deadline.
- The architecture documents (`extrusion`, `link`) change in the same pull request.
