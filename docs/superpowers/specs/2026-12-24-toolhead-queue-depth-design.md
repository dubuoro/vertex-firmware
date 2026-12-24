# Depth of the segment queue of the toolhead (#65)

## Intent

A run of ten minutes at the design rate leaves the queue of the toolhead (32 entries) neither full
nor empty, with a figure for the margin. A full queue and a late step already stop the stream and are
reported; how close the queue came to either end is not known.

The bound on the duration of a segment, which #65 also asks for, is in the code: an anchor at least
every 100 ms.

Not a goal: changing the size of the queue or the lead. Figures that ask for it are reported first.

## Approaches

1. No new code: ten minutes with no stop. Shows that the queue did not overflow, not the margin.
2. Two counters in the player, read by a bench command. **Chosen.**

## Change

`ExtruderPlayer` keeps, in the state context:

- `max`: the most entries the queue held after a push, anchors and segments;
- `dry`: the times a segment arrived with no step armed, that is, the player had nothing
  left to step. The start of each run counts one, so a single continuous run reads 1. A run with more
  than about 24 ms between two steps also drains the player; the two runs below have none.

`!th queue` on the console answers `th queue max %u dry %u` and clears both, over the bench frame
that `!th pass` uses. The counting is in `lib/toolhead`, covered by a host test; the command is in the
`-bench` images only.

"Empty" is the player with nothing to step. A queue with no entry while a segment plays is the normal
case and is not counted.

The empty side has no figure of margin: `dry` says whether the player ran out, not how close it came.

## Measurement

Both boards on the `-bench` images, no filament.

- **E alone:** `M83` and 18 lines of `G1 E1000 F1800` (30 mm/s, 12,555 steps/s, ten minutes), sent
  ahead so that the planner does not empty. A line takes at most 1275 mm.
- **Short segments with advance:** `M998`, `M83`, `K=0.1`, `G1` of 0.5 mm with `E0.025` at `F12000`
  for five minutes, sent by a script, in strokes of 1,000 mm on X out and back, with the X, Y and Z
  motors unplugged.

`!th queue` is sent before each run, which clears it, and read before the skew move.

Recorded for each: `max`, `dry`, every stop reported and `th rx dropped`.

The skew against the marker of the main board, which #65 also names, is read over a short move at the
end of each run with the analyser on STEP_X and on the step mirror of the toolhead, against the limit
of 100 us of #229.

## Verification

The host tests and checks pass. The limit: no stop, `max` under 32, and `dry` equal to the number of
runs. The figures are written in the report of phase 6 and in a comment on #65.
