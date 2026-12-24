# Extruder driver on the toolhead: implementation plan (#228)

**Spec:** `docs/superpowers/specs/2026-12-24-extruder-driver-design.md`

Each task starts with its failing test where the code runs on a host.

1. **proto:** `DRIVER` (`0x012`, 5 bytes) with `makeDriver`, `classify` and accessors;
   `StreamStop::NoDriver`; the bench command that reads the driver. Tests in `test_proto`.
2. **toolhead:** the player refuses a stream while the driver is not ready; `ToolheadPorts` gains
   the driver bus; `Toolhead` sets up, enables and disables. Tests in `test_extruder_player` and
   `test_skeleton`.
3. **app:** the main board sends `DRIVER` after each `SYNC` and on a change of its enable line, and
   says `no driver`. Tests in `test_skeleton`.
4. **targets:** the USART2 driver bus and the bench command of the toolhead, `!th drv` on the main
   board. Verified by the builds; the hardware behaviour is left to the bench.
5. **docs:** `link.md`, `extrusion.md`, `configuration.md`, `hardware.md`.

**Review focus:** a setup that fails must never leave the driver enabled; a UART that does not
answer must not hold the state task past the watchdog; a restarted toolhead must be set up again;
a configuration with a current above the full scale must be refused with nothing written.
