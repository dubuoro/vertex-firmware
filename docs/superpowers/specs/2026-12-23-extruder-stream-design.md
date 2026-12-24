# Extruder stream: design (#229)

## Intent

The extruder of the toolhead plays the E steps that `motion` plans, in step with XYZ, in the
production images. The wire behaviour is that of
[ADR 0006](../../adr/0006-extruder-step-delivery.md); the spike `spikes/can-link` is the reference
and its code is not reused as it stands.

## Goals and non-goals

- Goals: a time map on the toolhead; the encoder and the sink on the main board; the player and the
  20 ms deadline on the toolhead; each tested on the host, the whole stream on the virtual bus.
- Not here: the driver configuration (#228), the proof of every stop path on the bench (#231), the
  ten minute run (#65), a pulse made by the timer in hardware (#66).

## Approaches

- **Three slices, one pull request each** (chosen): time map, then encoder and sink, then player.
  An error of synchronisation, of encoding or of the toolhead shows in its own slice.
- One branch porting the spike: reaches the bench sooner, mixes the three kinds of error and makes
  one large pull request. Rejected.

## Decided

- Segment times are in ticks of 0.5 us ([time](../../architecture/time.md) §1), not the 1 us of the
  spike. A 16.12 interval then reaches 32.7 ms; a slower stretch starts from an anchor.
- The lead of the sink over the play stays what a pause cannot cut, about 34 ms. #65 measures
  whether it is enough; raising it makes a pause slower.

## Slice 1: the time map

- `FOLLOW_UP`, identifier `0x004`, main to toolhead: the main board time at the transmit-done of the
  last `SYNC`, and the sequence number of that `SYNC`. `SYNC` gains the sequence number.
- Main board: the transmit-done interrupt of the CAN controller keeps the tick of the `SYNC`;
  `hal::ICanBus` gives it to `app`, which sends the `FOLLOW_UP` in a later pass.
- Toolhead: the receive interrupt keeps the local tick of each frame, carried with the frame.
- `proto`: the alpha-beta estimator of the spike, in ticks and integers, with its gains, lock and
  relock values, giving a `TimeMap` used from main time to local time.
- The hello of the toolhead says whether the map is locked. Lock takes 16 pairs, 1.6 s.
- Builder call: a move with E is refused while the map is not locked (`!! toolhead not synced`);
  other moves are not affected. The refusal arrives with slice 2.
- Verified: host tests of the estimator and of both boards on the virtual bus; on the bench, after
  approval, the offset between a pin of each board.

## Slice 2: encoder and sink

- The sink receives ticks of the step stream. Stream tick 0 is an instant of the main board clock
  kept at each start of the output, so `main = start + stream`. Both clocks come from the 40 MHz
  crystal of the module; that they do not drift is checked on the bench.
- `proto`: a pure encoder from step times to anchors and segments within 5 us, with an anchor at a
  change of direction and at least every 100 ms. The direction is a flag of the segment frame.
- Frames of the stream take identifiers from `0x005`, below `SYNC` and `FOLLOW_UP` in priority.
- `app`: the sink, with the heartbeat every 5 ms while a run is on, `RESUME` before the first anchor
  of a run, the end flag at `endRun`, and `Rejected` while the controller has no room. An abort that
  never waits is added for the stop path.
- Verified: host, the decoded step times against the pushed ones, and the frames on the virtual bus.

## Slice 3: the player

- `lib/toolhead`: the queue of 32 segments, the integer playback and the deadline, behind a `hal`
  interface for the step timer; the STM32 implementation uses a compare channel of TIM2 and pulses
  PD0, with DIR on PD1.
- The deadline (20 ms), the latch of an e-stop and a reset stop the pulses and empty the queue; only
  a `RESUME` accepts the stream again.
- Verified: host, the step times of the toolhead against the plan over the virtual bus; bench, after
  approval and with no filament, STEP of the extruder mirrored beside STEP of the main board. The
  limit of the skew is written in #229 before it is measured.

## Left to the plans

The layout of each frame, the signatures of the new `hal` calls and the split into tasks.
