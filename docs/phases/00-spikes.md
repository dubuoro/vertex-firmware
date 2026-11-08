# Phase 0: Spikes

Status: IN PROGRESS        Verdict: build-system spike PASS with caveats (decision pending)

## Scope

Retire the largest risks with measured, throwaway experiments, each with its question and pass
criteria fixed in an issue before measuring. So far: the build-system layout (#2).

## Built

- `spikes/build-system/`: six layers (`core`, `hal`, `thermal`, `motion`, `toolhead`, `app`) as
  one PlatformIO library each under `lib/`, a target per image under `targets/`, built for
  `native`, `esp32s3` (ESP-IDF) and `stm32g0` (stm32cube), and a Unity test.

## Measurements

Windows 11, PlatformIO Core 6.1.19, `espressif32@7.0.1` (ESP-IDF 6.0.1, GCC 15.2),
`ststm32@19.7.0` (STM32Cube G0 1.6.2, GCC 7.2.1), `native` (GCC 15.2). Source: the spike,
commands in its README.

| Build                                                          | Result | Time   |
| -------------------------------------------------------------- | ------ | ------ |
| `native`, clean                                                | exit 0 | 1.5 s  |
| `native-test` (Unity, uses `app`, `motion`, `thermal`, `core`) | passed | 4.8 s  |
| `stm32g0`, clean                                               | exit 0 | 5.1 s  |
| `esp32s3`, clean                                               | exit 0 | 84.2 s |
| `esp32s3`, one lib file and the target edited                  | exit 0 | 4.7 s  |

Criteria from #2:

1. All three environments build the layers from `lib/`: **pass**. The four expected symbols
   from `core`, `hal`-using `motion`, `thermal` and `app` are in the ESP32-S3 ELF.
2. `native-test` runs a Unity test across layers: **pass**.
3. A forbidden include fails the image build: **partly**. `toolhead` including `motion` in the
   `stm32g0` image failed (`fatal error: vertex/motion/Motion.hpp: No such file`) because
   `motion` is in that environment's `lib_ignore`. `motion` including `app` (upward, not in its
   `library.json`) built without complaint in `native`: the libraries share one include path,
   so `library.json` `dependencies` isolate nothing. The Python layering check stays the guard
   for rank; `lib_ignore` guards the per-image closure.
4. Language-subset flags reach the layers: **pass**. `-fno-exceptions -fno-rtti
   -fno-threadsafe-statics` appear on `lib/` compile lines in all three environments.

## Bugs found

- **`build_src_filter` is ignored by ESP-IDF.** With `src_dir = targets`, the ESP32-S3 build
  compiled every target's `main.cpp` and failed on the toolhead's. A one-line
  `targets/CMakeLists.txt` naming the entry point fixes it.
- **Strict warnings do not reach `lib/`.** `tools/pio_warnings.py` appends to `projenv`, which
  covers `src_dir` only: `-Wconversion`, `-Wdouble-promotion` and the rest were absent from
  `lib/core` compile lines on every environment. The per-library `"build": {"flags": [...]}` in
  `library.json` applies them to that layer alone and works on all three.
- **IDF's `-std=gnu++26` wins on the ESP32-S3.** It is appended after the project's
  `-std=gnu++17`, so the layers compiled as C++26. Repeating `-std=gnu++17` in a library's flags
  is dropped as a duplicate; `-std=c++17` (distinct spelling) lands last and holds. For the
  target's own sources `target_compile_options` in `targets/CMakeLists.txt` does it.
- **Toolhead compiler is GCC 7.2.1** against GCC 15.2 elsewhere (#3, see below).
- SCons decides rebuilds by content, not timestamp: touching a file does not recompile it.
- `pio_warnings.py` fires `-Wsign-conversion` inside Unity's `unity_config.c` in the test
  environment: noise, not a failure.

## Toolhead compiler (#3)

Same sources, `stm32g0` environment, `ststm32@19.7.0`, Windows, clean builds. The registry's
newest `toolchain-gccarmnoneeabi` is `1.140201.0` (Arm GNU Toolchain 14.2.Rel1, GCC 14.2.1);
`1.120301.0` (12.3.1) was not tried.

| Toolchain  | Root image (empty `main`) | Link warnings         | Layered spike image |
| ---------- | ------------------------- | --------------------- | ------------------- |
| GCC 7.2.1  | 256 B flash, 28 B RAM     | 0                     | not measured        |
| GCC 14.2.1 | 336 B flash, 28 B RAM     | 4 (newlib-nano stubs) | 408 B flash         |

- The layered spike code (six layers, `-Wall -Wextra -Wconversion -Wdouble-promotion` on the
  target's sources) builds with no compiler warning under 14.2.1.
- New with 14.2.1: four `_close`/`_lseek`/`_read` "not implemented" warnings from newlib-nano
  (`-specs=nosys.specs` did not remove them) and a linker warning about a LOAD segment with RWX
  permissions from the framework's linker script. Neither changes the image.
- The root `platformio.ini` pins `1.140201.0`.

## Architecture changes

`conventions.md` section 9 and `overview.md` were rewritten for `lib/<layer>` and
`targets/<image>` after this report; the reasoning is in ADR 0001.

## Carried forward

- Issue #5: compare `lib_ignore` in `platformio.ini` with the `TARGETS` table in
  `tools/check_layering.py`.
