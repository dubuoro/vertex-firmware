# Pressure advance set by the job (#230)

## Intent

The extruder follows the XY velocity profile with a pressure advance `K`, set by the job and held at a
ceiling of the configuration (ADR 0012), so that the flow at the nozzle follows the path through
accelerations. Zero turns it off.

## Approaches

- **1:** the term `K * dE/dt` straight from the profile, with a ramp where it jumps at a junction.
  Little code and no look ahead. The extruder works harder and a `K` tuned elsewhere may not fit.
- **2, chosen:** the term smoothed over a window. No jumps, at the price of using the profile half a
  window ahead.

## Design

**Job values.** `M900 K<s>` and `SET_PRESSURE_ADVANCE ADVANCE=<s>`, which are ignored today, set `K`
in seconds. It is 0 from boot and holds until another line: there is no start of a job yet to reset it. A request above `pressure_advance_max_s`, a new value of the
configuration (blob version 4), is limited to it and answered with `// limited:`. A negative value is
refused. `K` reaches the planner in the ordered stream of the moves, as the other job limits do.

**What gets it.** Moves with XY motion and a positive E. A move of E alone, a retraction, a travel
and Z alone get none.

**The curve.** With `x = E + K * dE/dt`, the extruder follows the weighted mean of `x` over a window
of 40 ms centred on each instant, the weight falling linearly from the centre to zero at the ends, as
Klipper does, so that a `K` tuned there carries over. The window is a constant of the firmware. The
mean is taken in closed form from the trapezoid of each block, and a step is at the crossing of a half step, found on samples
1 ms apart. With `K` at 0 in the whole window the step times are computed as today.

**Look ahead.** The motion context prepares the parts one ring (32 ms) past the buffer being
written, and hands E over about 2 ms past it: the 20 ms ahead that the window needs are known
already. The lead of the sink and the latency of a pause do not change.

**At a pause.** Steps already handed over were computed with the profile as it would have gone on.
From the cut the curve follows the brake, and the extruder catches up with it from where it is. The
difference is of hundredths of a millimetre of filament for about 40 ms, and none is left at rest:
the count of steps at the end is that of E.

**Limits.** The planner is not changed. The term adds about `K * r * a` to the speed of E, `r` the
filament per millimetre of path: 4 mm/s at `K` 0.04, `r` 0.033 and 3000 mm/s^2.

## Verification

- Host: the step times against the profile with `K` 0 (unchanged) and above 0; the total of steps at
  rest; a junction with a travel, with no burst of steps; a pause in an advance; the ceiling and the
  lines that set `K`.
- Later, on the board and after approval: the cost in the motion task (#151) and a print.

## Not in this work

- A window set by the job or by the configuration.
- The effect of `K` on the flow, and its tuning.
