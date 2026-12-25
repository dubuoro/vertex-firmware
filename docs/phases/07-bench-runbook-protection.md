# Phase 7 bench runbook: protection of the hotend

Verifies #258 and #68. Flashing needs approval. **The hotend heater is disconnected for the whole
run**, and its thermistor too: 99 kOhm between PA3 and ground at the thermistor connector stands in
for it. The board's 4.7 kOhm pull-up stays.

## Setup

- Both boards on the `-bench` images of the same commit.
- Analyser D0: the end of the 99 kOhm that goes into the PA3 pin of the connector. D1: PD3 on the
  RGB header, the mirror of the gate. Ground to the board.
- **Nothing of the analyser on the heater terminal**: it is at the supply voltage.
- A short or the 300 Ohm is touched **across** the 99 kOhm, which stays: removed first, the board
  sees an open sensor.

## Levels

D1 is high while the gate is on. D0 is high with 99 kOhm and low with a short or 300 Ohm.

The analyser input loads PA3 and reads high when floating (measured: count 3910 without it, about
3360 with it on the pin). D0 gives no edge when the sensor is opened, and it comes off the circuit
for step 3: left on it, the open sensor may read under the open limit and not stop.

## Steps

After a step that ends in a stop both boards are reset: the main board first, then `M999` for the
toolhead. `!th heat 100` gives 20 s before the runaway stop, and the fault is made within them.

| Step | Command        | Action on PA3         | Expected                                     |
| ---- | -------------- | --------------------- | -------------------------------------------- |
| 1    | none           | none, for 60 s        | No stop, D1 low                              |
| 2    | `!th heat 200` | none                  | D1 high for 20 s, then low: `hotend runaway` |
| 3    | `!th heat 100` | pull the resistor out | D1 falls: `sensor`                           |
| 4    | `!th heat 100` | short across          | D0 falls, D1 falls within 100 ms: `sensor`   |
| 5    | `!th heat 100` | 300 Ohm across        | D0 falls, D1 falls within 100 ms: `over`     |
| 6    | `!th heat 100` | none, then `M112`     | D1 falls                                     |
| 7    | `!th heat 100` | none, pull CAN cable  | D1 falls; the time is not measured here      |
