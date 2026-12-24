# Cost of pressure advance on the main board (#151)

## Intent

The cost of pressure advance on core 1 of the ESP32-S3 is measured on the production code, against
the budgets of `resources` section 3. The shaper part of #151 belongs to phase 10, so #151 stays
open.

Pressure advance does not run in the step fill, which the issue names. It runs in the motion task
(`Motion::emitSmooth`), on the same core. The result is held against the fill budget of 30%, which it
is expected to leave as it is, and against the 60% of the whole core.

Not a goal: making the computation cheaper. A budget that is missed is reported, and what follows is
not decided here.

## Approaches

1. No new code, totals of `!fill` with and without the advance. Gives the mean cost, and the peak
   only through the gap of `!beat`.
2. The longest pass of the motion task added to `!fill`. Gives mean and peak on the real firmware.
   **Chosen.**
3. A microbenchmark of `EAdvance` with a window full of spans. Isolates the worst case, with more
   code and without the running system.

## Change

In the `-bench` image only: `StepOutput::countService` keeps the longest value it is given,
`resetFillStats` clears it, and `!fill` prints it as `pass %u us`. The value is that of one pass of
the motion task without the fills that interrupted it.

## Measurement

Main board with the X, Y and Z motors unplugged, unplugged and plugged back with the power off. The
toolhead stays connected, as E goes to it over CAN, and the extruder turns with no filament. The
stored configuration is written with temporary limits of 500 mm/s on X and Y, 100 mm/s on Z and
60 mm/s on the extruder, so that the advance is not clipped, and restored after.

Two paths, each with `K=0` and `K=0.1`, `!fill` cleared before each run:

- **Long moves:** XYZ at 40,000 steps/s each, with E near 30 mm/s.
- **Short segments:** collinear `G1` of 0.5 mm in one direction with E, so that many spans fall in
  the window of 40 ms.

Recorded for each run: longest fill, fill and motion task as a share of the run (`fills` times
512 us), longest pass, and whether the run ended in an e-stop, which an underrun raises. The cost of
the advance is the difference between the two values of `K`.

## Verification

The host build and checks pass. The table of the four runs is written in the report of phase 6 and in
a comment on #151.
