# Overview

Firmware for a two-board 3D printer: an ESP32-S3 main board and an STM32G0B1 toolhead (BTT
EBB42 v1.2) joined by CAN. One repository builds both firmware images and a host build used for
tests and simulation. Rules that bind every change are in `CLAUDE.md`; code conventions are in
[conventions](conventions.md); what the machine is for is in [scope](scope.md); the boards,
their pinouts and the silicon limits are in [hardware](hardware.md); the machine configuration is
in [configuration](configuration.md) and the global state in [state](state.md); time in [time](time.md); the
messages between the boards in [link messages](link.md); the commands the main board takes in
[G-code](gcode.md);
the steps of the extruder in [extrusion](extrusion.md), the bed mesh in [bed mesh](bed-mesh.md), the update of the toolhead in [update](update.md)
and the safe states and stop latencies in [safety](safety.md).

## 1. Images

| Image   | Board              | Compiles                                                               |
| ------- | ------------------ | ---------------------------------------------------------------------- |
| esp32s3 | Main board         | Motion, G-code, storage, web, the thermal control of the bed           |
| stm32g0 | Toolhead           | The thermal control of the hotend, the CAN client                      |
| host    | The development PC | Every portable layer, against a simulated platform and virtual CAN bus |

The bed heater belongs to the main board and the hotend heater to the toolhead, so `thermal`
runs on both.

## 2. Layers

Dependencies point strictly downward; a layer includes itself or a lower rank, and the layers
of one rank never include each other.

| Rank | Layer                                            | Role                                                |
| ---- | ------------------------------------------------ | --------------------------------------------------- |
| 4    | `web`                                            | HTTP and WebSocket front end                        |
| 3    | `app`, `toolhead`                                | Composition: wire the modules of one board          |
| 2    | `motion`, `thermal`, `gcode`, `proto`, `storage` | Independent modules                                 |
| 1    | `hal`                                            | Hardware interfaces (`I`-prefixed, abstract)        |
| 0    | `core`                                           | Types, containers and constants; depends on nothing |

`app` is the composition layer of the main board and `toolhead` that of the toolhead. A
coupling between two modules is an interface owned by the consumer and implemented by the
composition layer, never an include between siblings.

`web` knows Moonraker and no socket. It reads the machine and commands it through `web::IMachine`,
which the composition root implements: a command of the browser is the line that the serial console
would send, so the refusals are the same, and only the e-stop goes past the queue of lines. The
implementation is `web::Bridge`, which is also the second console of `app` and crosses between the
server task and the state task with no lock. The sockets are in the platform of the main board: a
WebSocket on port 7125 for two clients, with no login, which refuses a page of another origin, and
the files of Mainsail on port 80. A path with no extension is answered with the page, and any other
file that is missing with 404; only the files under `/assets/`, whose names follow their content,
are cached by the browser.

The station joins with Protected Management Frames when the access point offers them. After a reset
the access point can still hold the association of before and refuse the next one (reason 208), and
the board joins about 15 s after the boot, on a retry. The delay is accepted: without the protection
a forged frame disconnects the board, and the web interface with its e-stop is then out of reach
(#202).

Each image compiles only the layers it lists. A layer may include another only when every
image that contains it also contains the other.

| Image   | Layers                                                                        |
| ------- | ----------------------------------------------------------------------------- |
| esp32s3 | `core`, `hal`, `proto`, `thermal`, `motion`, `gcode`, `storage`, `app`, `web` |
| stm32g0 | `core`, `hal`, `proto`, `thermal`, `toolhead`                                 |

`thermal` includes neither `proto` nor the CAN interface of `hal`. The toolhead cuts its own
heater without asking the main board, so the protection is local; losing the bus is handled in
`toolhead`, which calls into `thermal`, never the other way round.

Each layer is one library under `lib/<layer>/` and each image has a directory under
`targets/`; [conventions](conventions.md) §9 gives the layout. Vendor headers are legal only in
`targets/<image>/platform/`. `tools/check_layering.py` holds the same table and fails the
build on a violation; the two are changed together.
