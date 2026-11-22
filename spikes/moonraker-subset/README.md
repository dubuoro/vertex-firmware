# Moonraker subset spike (#27)

Throwaway. The question is in the issue: can the ESP32-S3 serve a Moonraker-compatible subset that
Mainsail runs against, what does it cost, and which internal state must exist to feed it. This
directory holds the host part; the same answers run on the board in `spikes/step-generation` (plan 12 of
experiment 3, environment `exp3_moonraker`). Nothing here is production code.

## Method

- `tools/mock_moonraker.py` (standard library only) serves the Mainsail files and answers HTTP
  endpoints and JSON-RPC methods over `/websocket` with fixed values, and records every request in
  a JSON-lines log. A method it does not know is answered with an error and logged.
- Mainsail v2.19.0 (the release zip, 3,137,812 bytes) was run in Chrome against it on 2026-11-21.
- `tools/extract_mainsail_api.py <www_dir>` lists the methods and paths that appear as strings in the
  client's code, which is the upper bound of what the client can call.

## Size of the client (question 2)

193 files, 9,965,673 bytes raw, 3,103,899 bytes with each file compressed by gzip (the zip is
3,137,812). The largest files are `index` (1.83 MB), `Viewer` (1.25 MB), `vuetify` (1.10 MB) and
`echarts` (0.60 MB). Where they live is not decided: a flash partition has to hold at least 3.1 MB
beside the OTA slots (#25), and the SD card holds them but the interface then needs the card.

## What the client asked for, by running it

Each of these was answered and Mainsail showed what it should:

- Connection: `server.connection.identify`, `server.info`, `server.config`, `machine.system_info`,
  `machine.proc_stats`, `server.database.list`, `server.database.get_item`,
  `server.database.post_item`, `server.files.get_directory` (for `gcodes` and `config`),
  `server.webcams.list`, `server.gcode_store`, `server.temperature_store`, `printer.info`,
  `printer.objects.list`, `printer.objects.query` and `printer.objects.subscribe`. It reads
  `/config.json` and `/server/files/config/.theme/maintenance.json` over HTTP; the second is allowed
  to answer 404.
- The subscription asks for 14 objects with every field: `configfile`, `display_status`,
  `extruder`, `fan`, `gcode_move`, `heater_bed`, `idle_timeout`, `motion_report`, `pause_resume`,
  `print_stats`, `system_stats`, `toolhead`, `virtual_sdcard` and `webhooks`. The temperature panel
  appears only with a `heaters` object that lists `available_heaters`.
- A console command is `printer.gcode.script` with the line. The text the console shows arrives as a
  `notify_gcode_response` notification, not as the result of the call; an answer that holds `T:` was
  not shown by the console.
- A heater target typed in the panel arrives as a Klipper command (`SET_HEATER_TEMPERATURE
  HEATER=heater_bed TARGET=60`), not an `M140`. The adapter in `web` translates it.
- A file in `server.files.get_directory` has the key `filename` (not `path`); Mainsail then calls
  `server.files.metadata`, and the call comes in a JSON-RPC batch (an array), which the answer
  must be too.
- The client follows `notify_status_update`: a temperature raised once a second moved on the panel.

Not exercised through the interface: starting, pausing and cancelling a print, the upload, the
download of a file for the viewer, the emergency stop and the restart. They are known from the
client's code only.

## What the client can call (upper bound)

73 methods and 18 HTTP paths in v2.19.0, in `extract_mainsail_api.py`'s output. By need:

- **Connection and state** (the list above): 17 methods.
- **Print and machine control**: `printer.print.start`, `.pause`, `.resume`, `.cancel`,
  `printer.emergency_stop`, `printer.restart`, `printer.firmware_restart`,
  `printer.query_endstops.status`, `printer.extruder.can_extrude`.
- **Files**: `server.files.list`, `.metadata`, `.metascan`, `.delete_file`, `.move`, `.copy`,
  `.post_directory`, `.delete_directory`, `.zip`; over HTTP `POST /server/files/upload` and
  `GET /server/files/gcodes/<name>` and `/config/<name>`.
- **History and queue**: `server.history.list`, `.totals`, `.delete_job`; `server.job_queue.*`.
- **Not needed for a first adapter** (an interface that hides them still works): `machine.update.*`,
  `machine.services.*`, `machine.device_power.*`, `machine.timelapse.*`, `server.spoolman.*`,
  `server.announcements.*`, `server.sensors.list`, `server.logs.rollover`, `server.webcams.*`,
  `machine.reboot`, `machine.shutdown`, `server.restart`.

## Internal state that the objects need

| Object the client reads                                 | Internal source                                                     |
| ------------------------------------------------------- | ------------------------------------------------------------------- |
| `webhooks`                                              | the top-level state ([state](../../docs/architecture/state.md) §7)  |
| `print_stats`, `pause_resume`                           | the job facet, with the file name and the elapsed times             |
| `toolhead` (position, homed axes)                       | the homed mask and the commanded position; limits from the config   |
| `gcode_move`                                            | the job state of the G-code module (speed and extrusion factors)    |
| `extruder`, `heater_bed`, `heaters`                     | `thermal` of each board; the list of heaters from the configuration |
| `motion_report`                                         | the physical position and velocity (the commanded one is not it)    |
| `virtual_sdcard`                                        | the SD job: file, progress, position                                |
| `configfile`                                            | the machine configuration, as the settings the client reads         |
| `fan`, `idle_timeout`, `display_status`, `system_stats` | constants or derived; the fan has no pin yet (#29)                  |

## Not measured

The mock answers with fixed values. The cost on the board is in `docs/phases/00-spikes.md` ("Moonraker subset
(#27)"). `tools/gen_board_data.py` turns the mock's answers into `moonraker_data.inc`, which the board image
includes. `tools/pack_www.py` packs the files into the image of the `www` partition and `tools/load_www.py` loads them from the board the way a
browser does (the board is flashed with `partitions_exp3_www.csv` and the image is written at 0x120000 with `esptool`).
To run it: flash `exp3_moonraker`, serve Mainsail from the PC with its `config.json` listing the board in
`instances` (and `instancesDB` set to `json`), send `/go` to the board and open the page; the board prints its
RAM and request counters every 5 s.
