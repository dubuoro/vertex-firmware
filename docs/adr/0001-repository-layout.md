# 0001. Repository layout: one library per layer, one directory per image

Status: Accepted
Date: 2026-11-07
Related: #2, #3, #5, [phase 0 report](../phases/00-spikes.md)

## Context

The first layout split every layer across `include/vertex/<layer>` and `src/<layer>`, and
expressed what each image compiles twice: `build_src_filter` for the host and the toolhead,
`src/CMakeLists.txt` for the main board, because ESP-IDF ignores `build_src_filter`. Nothing
checked that the two agreed.

The build-system spike (#2) built six layers as one PlatformIO library each under `lib/`, for
the host, the ESP32-S3 (ESP-IDF 6.0.1) and the STM32G0 (stm32cube), with a Unity test. Measured
in the phase 0 report:

- All three environments and `native-test` build and pass. Clean builds took 1.5 s (host),
  5.1 s (STM32G0) and 84 s (ESP32-S3); an edit to one layer file and the target rebuilt the
  ESP32-S3 in 4.7 s.
- `lib_ignore` removes a layer from an image on all three, and an include of the removed layer
  fails that build.
- `library.json` `dependencies` isolate nothing: an upward include built.
- ESP-IDF ignores `build_src_filter`; a one-line `CMakeLists.txt` naming the entry point fixes
  the ESP32-S3 target.
- Strict warnings from `tools/pio_warnings.py` do not reach `lib/`; `build.flags` in a
  `library.json` does, on all three.
- ESP-IDF appends `-std=gnu++26` after the project's `-std`; `-std=c++17` in a layer's flags
  lands last.
- A function in a `lib/` layer with a section attribute landed in internal RAM on the
  ESP32-S3 (0x40377620, inside the range `tools/check_iram.py` checks).

## Decision

Each layer is one PlatformIO library under `lib/<layer>/` holding its headers and sources, each
image has its own directory under `targets/` (used as `src_dir`) with its composition root and
`platform/`, and each firmware environment lists the layers it does not compile in `lib_ignore`.
Rank and forbidden edges stay with `tools/check_layering.py`.

## Consequences

- A layer is one directory, so a module's public and private headers are visible together and
  the image's closure is stated once, in `platformio.ini`.
- An include of a layer outside the image fails the image build, not only the check.
- `lib_ignore` and the `TARGETS` table in `check_layering.py` state the same fact twice, with
  nothing making them agree yet (#5).
- Four settings are needed and documented in `conventions.md` §9: the entry-point
  `CMakeLists.txt`, per-layer warning flags, `-std=c++17` in a layer's flags on the ESP32-S3,
  and the repeated `-std=gnu++17` in the target's CMake.
- Untested: ESP-IDF linker fragments (`linker.lf`) belong to IDF components, and layers are not
  components. Placement by section attribute works. If the step path needs a fragment, `motion`
  becomes a component, which would be revisited here.
- The toolhead compiles with GCC 7.2.1 against GCC 15 elsewhere (#3); the layout does not
  depend on it, but code written before it is resolved may not build for the toolhead.
- Revisit if PlatformIO changes how it builds `lib/` with the espidf framework, or if the
  linker-fragment case above arises.
