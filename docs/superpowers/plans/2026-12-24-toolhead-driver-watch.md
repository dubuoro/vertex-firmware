# Watch of the toolhead driver (#241)

**Spec:** `docs/superpowers/specs/2026-12-24-toolhead-driver-watch-design.md`

One task, test first.

1. Tests in `test/test_skeleton/test_main.cpp` against `tool_tmc`: reset, shutdown and silent driver
   during a move; loss at rest; two failed transfers are noise; no setup while `DRIVER` says enabled;
   `M998` and an extrusion after the loss.
2. `proto`: `StreamStop::DriverLost = 6`, accepted by `classify`.
3. `toolhead`: `ExtruderPlayer::driverLost()`, `Toolhead::watchDriver(now)`, the hold in
   `applyDriver`.
4. `app`: `MainBoard::stopForStream` handles `DriverLost` with `driverLost()` and `endMove()`.
5. `docs/architecture/`: link, extrusion, configuration, state, safety.
6. `python tools/check_all.py`, `pio test -e native-test`, both firmware builds.
