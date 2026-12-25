# Phase 7 bench runbook: protection of the hotend

Verifies #258 and #68. Flashing needs approval. **The hotend heater is disconnected for the whole
run**, and its thermistor too: resistors on PA3 stand in for it. The board's 4.7 kOhm pull-up stays.

## Setup

- Both boards on the `-bench` images of the same commit.
- Analyser: PB13 at the heater terminal, and the sensor side of the resistor on PA3.
- Motor supply off unless a step below needs the drivers.

## Steps

After a step that ends in a stop both boards are reset: the main board first, then `M999` for the toolhead.

| Step | PA3 to ground         | Command        | Expected                                             |
| ---- | --------------------- | -------------- | ---------------------------------------------------- |
| 1    | 99 kOhm               | none           | No stop for 60 s, PB13 low                           |
| 2    | 99 kOhm, then open    | none           | Stop, `hotend sensor`                                |
| 3    | 99 kOhm, then short   | none           | Stop, `hotend sensor`                                |
| 4    | 99 kOhm, then 300 Ohm | none           | Stop, `hotend over temperature`                      |
| 5    | 99 kOhm               | `!th heat 200` | PB13 high; after 20 s, `hotend runaway` and PB13 low |
| 6    | 99 kOhm, then open    | `!th heat 100` | PB13 low within 100 ms of the change                 |
| 7    | 99 kOhm               | `!th heat 100` | `M112`: PB13 low                                     |
| 8    | 99 kOhm               | `!th heat 100` | CAN cable pulled: PB13 low within 310 ms             |

For steps 2 to 4 and 6 the time is read from the edge on PA3 to the fall of PB13; with PB13 already
low, from the stop seen on the console, which is not a measurement of the 100 ms.
