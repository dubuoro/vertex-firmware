# Scope

What the firmware is for. It records the choices made; anything not decided here is an open
issue, not an assumption.

## 1. In scope now, and planned later

| Area          | Now                                       | Later                                            |
| ------------- | ----------------------------------------- | ------------------------------------------------ |
| Kinematics    | Cartesian                                 | CoreXY                                           |
| Extruders     | One, on the toolhead                      |                                                  |
| Toolheads     | One (BTT EBB42 over CAN)                  |                                                  |
| Homing        | End stop switches, two passes             |                                                  |
| Bed levelling | Manual probe                              | SuperPINDA (inductive probe)                     |
| Web API       | Moonraker-compatible, enough for Mainsail | An own API and interface                         |
| Input shaping | Not implemented                           | Per-axis shaper in the step generator (phase 10) |

The machine is of the class assumed by the step-generation spike (#12): R = 40,000 steps/s per
axis as the design rate, 80,000 as the stress case.

There is no sensorless homing: the end stops are mechanical switches and the DIAG outputs of the
drivers are not used for homing.

## 2. Not decided

- The global state model (IDLE, PRINTING, ERROR, ESTOP and the rest): #28.
- Signals missing from [hardware](hardware.md): a physical e-stop input, fans, the probe
  input, the toolhead's heater, thermistor and fan pins, an accelerometer: #29.
- Secure boot and flash encryption (irreversible): decided in the storage spike, #25.

## 3. Rules the scope adds

- A Klipper or Moonraker concept (object names, print states) exists only in the `web`
  adapter. Nothing below `web` takes its shape from them.
