# Pressure advance set by the job (#230)

**Spec:** `docs/superpowers/specs/2026-12-24-pressure-advance-design.md`

Test first, two parts.

1. `motion`: `Planner::setPressureAdvance`, `Block::advance_s` and `smooth`; `EAdvance` (spans of the
   E profile, weighted mean, steps at the crossings); `Motion::setPressureAdvance` and the hand-over
   in `emitE`, cut at a pause.
2. `gcode`, `storage`, `app`: the two lines, `pressure_advance_max_s` (blob version 4), the ceiling
   and the report; `docs/architecture/`.
