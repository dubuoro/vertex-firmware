<h1 align="left"><img src="docs/assets/logo.png" alt="Vertex, 3D printer firmware" width="320"></h1>

[Status](#status) · [Design](#design-in-short) · [Building](#building-and-testing) ·
[Documentation](#documentation) · [License](#license)

Firmware for a two-board 3D printer: an ESP32-S3 main board and a BTT EBB42 toolhead
(STM32G0B1) joined by CAN. It is written from scratch in C++17: the motion planner and step
generator, the G-code console, the web interface, the jobs from the SD card and the CAN link between
the boards. One repository builds both firmware images and a host build used for tests and
simulation.

> **This firmware is not ready for use.** No print with filament was made.
> Its heating and thermal protection have run on one bench machine only, with pins and part numbers
> of that machine. Read the code and the documents before putting it on any hardware.

## Status

Phase 9 (Bed mesh) is open. Progress and exit criteria are in
[docs/phases](docs/phases/README.md).

| Works on the bench machine                                                                    |
| --------------------------------------------------------------------------------------------- |
| Planned, pausable motion of X, Y and Z, with homing and e-stop                                |
| G-code from the serial console or from Mainsail, served over Wi-Fi                            |
| Jobs from the SD card, with pause, resume and cancel, and the browser closed or not           |
| Files of the card in Mainsail: upload, folders, rename, delete, thumbnails and estimated time |
| Settings of Mainsail, the dashboard layout included, kept on the SD card                      |
| CAN link to the toolhead, with its watchdog and its update over the cable                     |
| The extruder in step with XYZ, with pressure advance (no filament yet)                        |
| Extruder steps on the toolhead, within 22 us of the X steps of the main one                   |
| Hotend and bed held at temperature, with thermal protection and fans                          |

| Not there yet                                | Phase        |
| -------------------------------------------- | ------------ |
| Bed mesh, probed by hand                     | 9, open      |
| A first print with filament, long soak tests | 10, proposed |
| Input shaping                                | 11, deferred |
| Resume of a job after a power cut            | none         |

Known problems are in the [issues](https://github.com/dubuoro/vertex-firmware/issues); those left by
the last phase are listed in its [report](docs/phases/08-storage-jobs.md).

## Design in short

- **Safety is structural.** Watchdogs and the e-stop path are never behind a flag, and each board
  stops by itself when the other goes silent.
- **The motion path never blocks:** no allocation, mutex, flash access or logging in it.
- **The host is a first-class target.** Every portable layer, the CAN link included, is tested on
  the PC against a simulated platform.
- **Measured, not assumed.** Timing claims come from a logic analyser on the bench, and are written
  in the phase reports.

## What it builds

| Image   | Board              | Role                                              |
| ------- | ------------------ | ------------------------------------------------- |
| esp32s3 | Main board         | Motion, G-code, storage, web, bed heater          |
| stm32g0 | Toolhead (EBB42)   | Hotend heater, extruder, CAN client               |
| host    | The development PC | Every portable layer against a simulated platform |

The boards, their pinouts and the silicon limits are in
[docs/architecture/hardware.md](docs/architecture/hardware.md); what the machine is for is in
[docs/architecture/scope.md](docs/architecture/scope.md).

## Layout

| Path       | What                                                            |
| ---------- | --------------------------------------------------------------- |
| `lib/`     | One PlatformIO library per layer (`core`, `hal`, `motion`, ...) |
| `targets/` | One directory per image: composition root and platform code     |
| `test/`    | Unity tests, run on the host                                    |
| `tools/`   | CI checks and build scripts, run locally the same way           |
| `spikes/`  | Throwaway experiments, outside every check                      |
| `docs/`    | Architecture, decision records, phase reports, references       |

Dependencies point strictly downward through the layers, and each image compiles only the
layers it lists. The table and its rules are in
[docs/architecture/overview.md](docs/architecture/overview.md); why the repository has this
shape is in [ADR 0001](docs/adr/0001-repository-layout.md).

## Building and testing

[PlatformIO](https://platformio.org/) and Python 3.13 with the pinned tools. The main-board image
reads the Wi-Fi network from `targets/esp32s3/platform/net_secrets.hpp`, which is not in the
repository: copy `net_secrets.example.hpp` and fill it in; without the file it starts no network.

```none
pip install -r requirements-dev.txt
```

| Command                        | What it does                                                                  |
| ------------------------------ | ----------------------------------------------------------------------------- |
| `pio run -e native`            | Builds the host image                                                         |
| `pio run -e esp32s3`           | Builds the main-board image, which carries the toolhead image: build it first |
| `pio run -e stm32g0`           | Builds the toolhead image                                                     |
| `pio test -e native-test`      | Runs the host tests                                                           |
| `python tools/check_all.py`    | Format, layering, libraries, markers, ISR-safe, double, markdown, sdkconfig   |
| `python tools/check_issues.py` | Checks that every issue cited by a code marker is open                        |

Run `check_all.py` and the tests before committing. On Windows, use the interpreter that has
`requirements-dev.txt` installed and run `pio` from PowerShell.

The `esp32s3-bench` and `stm32g0-bench` environments add fault commands for bench tests and are not
for normal use.

Flashing, heating or moving the bench printer needs explicit approval.

## Documentation

| Where                                               | What                                           |
| --------------------------------------------------- | ---------------------------------------------- |
| [docs/architecture/](docs/architecture/overview.md) | The design as it is now                        |
| [docs/adr/](docs/adr/README.md)                     | Why significant decisions were made            |
| [docs/phases/](docs/phases/README.md)               | Plan, history per phase and the risk register  |
| [docs/references/](docs/references/README.md)       | Sources of the vendor documents, with hashes   |
| [CLAUDE.md](CLAUDE.md)                              | The non-negotiable rules and the working rules |

Code conventions are in [docs/architecture/conventions.md](docs/architecture/conventions.md).

## Tracking work

GitHub Issues are the only tracker. Code markers carry a real issue number (`TODO(#123)`), and
commits follow Conventional Commits and reference the issue. The rules are in
[CLAUDE.md](CLAUDE.md).

## License

Copyright (C) 2026 Eduardo Buoro.

Vertex is free software: it can be redistributed and modified under the terms of the
[GNU General Public License](LICENSE), version 3 or any later version. It comes with no warranty;
a printer heats and moves, and whoever runs this firmware does so at their own risk.

Third-party code and programs:

- `lib/web/include/vertex/web/third_party/jsmn.h`: [jsmn](https://github.com/zserge/jsmn) by Serge
  Zaitsev, MIT licence.
- [Mainsail](https://github.com/mainsail-crew/mainsail), GPL-3.0, is the web interface. It is not
  part of this repository: it is packed into the board's flash from its own release.
