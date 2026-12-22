# Vertex

Firmware for a two-board 3D printer: an ESP32-S3 main board and a BTT EBB42 toolhead
(STM32G0B1) joined by CAN. One repository builds both firmware images and a host build used
for tests and simulation.

**Status: phase 4 (web interface) is done; phase 5 (CAN and toolhead) is next.** The main board
homes and moves X, Y and Z from G-code sent over the serial console or from Mainsail, which it
serves over Wi-Fi. There is no extrusion and no heating yet. Progress and exit criteria are in
[docs/phases](docs/phases/README.md).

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

| Path       | What                                                             |
| ---------- | ---------------------------------------------------------------- |
| `lib/`     | One PlatformIO library per layer (`core`, `hal`, `motion`, ...)  |
| `targets/` | One directory per image: composition root and platform code      |
| `test/`    | Unity tests, run on the host                                     |
| `tools/`   | CI checks and build scripts, run locally the same way            |
| `spikes/`  | Throwaway experiments, outside every check                       |
| `docs/`    | Architecture, decision records, phase reports, vendor references |

Dependencies point strictly downward through the layers, and each image compiles only the
layers it lists. The table and its rules are in
[docs/architecture/overview.md](docs/architecture/overview.md); why the repository has this
shape is in [ADR 0001](docs/adr/0001-repository-layout.md).

## Building and testing

Python 3.13 with the pinned tools:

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

Flashing, heating or moving the bench printer needs explicit approval.

## Documentation

| Where                                               | What                                           |
| --------------------------------------------------- | ---------------------------------------------- |
| [docs/architecture/](docs/architecture/overview.md) | The design as it is now                        |
| [docs/adr/](docs/adr/README.md)                     | Why significant decisions were made            |
| [docs/phases/](docs/phases/README.md)               | Plan, history per phase and the risk register  |
| [docs/references/](docs/references/README.md)       | Vendor schematics and datasheets, with hashes  |
| [CLAUDE.md](CLAUDE.md)                              | The non-negotiable rules and the working rules |

Code conventions are in [docs/architecture/conventions.md](docs/architecture/conventions.md).

## Tracking work

GitHub Issues are the only tracker. Code markers carry a real issue number (`TODO(#123)`), and
commits follow Conventional Commits and reference the issue. The rules are in
[CLAUDE.md](CLAUDE.md).
