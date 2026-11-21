# Hotend control cost spike (issue #21)

Throwaway code that answers whether the Cortex-M0+ of the toolhead (64 MHz, no FPU) can run the
hotend loop in single-precision float with the CAN link active, and how fast it can cut the heater by
itself (`CLAUDE.md` rule 3). The method is in the issue. **Nothing here is production code and nothing
here is the protection of phase 7**: the limits and the gains are those of the spike.

**The heater stays physically disconnected** in every run on the board. The thermistor input is driven
by a resistor or a potentiometer and the heater output is only read on the analyser. Flashing the board
needs approval for each run.

## Layout

| Path                     | What                                                                                      |
| ------------------------ | ----------------------------------------------------------------------------------------- |
| `shared/hotend_math.hpp` | The conversion of an ADC count, a PID and the raw-count cut-off, in float and in integers |
| `sim/hotend_sim.cpp`     | Host check of that math, step 1; no board                                                 |

The board's firmware and its analysis (step 2) are not written yet.

## Step 1: the host check

```text
g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Ishared sim/hotend_sim.cpp -o hotend_sim
hotend_sim
```

It exits 0 when every check holds. It prints:

- the error of the float conversion and of four sizes of table with linear interpolation, against a
  `double` reference, over every ADC count from 0 to 300 C;
- the operations in one iteration of the float path (each is a library call on the Cortex-M0+);
- a closed loop of 300 s around a model of a 40 W block of 22 J/K with a 3 s sensor lag, with the float
  and the integer controllers side by side;
- a check that the integer PID gives the same result in 32 bits as in 64 over two million random steps,
  at the loop's gains and at ten times them;
- the cut-off on the raw count: the compare trips exactly at the limits and nowhere between.

**What it does not say:** how many cycles any of this takes on the Cortex-M0+. No cost per operation is
assumed; that is the measurement of step 2. The plant, the gains and the limits are the spike's, chosen
so the loop settles in the model, not tuned for a real block. The NTC is the one of `hardware.md`
(PA3, 100 kOhm B3950, 4.7 kOhm pull-up).

## The resistors of the bench

A static value stands in for the thermistor, between PA3 and ground with the NTC disconnected; the
board's 4.7 kOhm pull-up stays. The cost and the jitter are read at several fixed values, and the
cut-off with the value changed by hand: the latency measured is from the firmware's own detection (the
marker pin) to the heater output, so when the resistor is changed does not matter. The over-temperature
limit of the bench runs is 250 C, a count of 273 or less; the host check confirms the parts at 5%:

| Resistor | Counts at -5% to +5% | About | Cut-off |
| -------- | -------------------- | ----- | ------- |
| 99 kOhm  | 3,900 to 3,918       | 25 C  | No      |
| 10 kOhm  | 2,740 to 2,829       | 88 C  | No      |
| 1 kOhm   | 689 to 748           | 184 C | No      |
| 300 Ohm  | 234 to 257           | 258 C | Trips   |
| none     | 4,095                | open  | Trips   |
| a short  | 0                    | short | Trips   |

## Step 2: on the board

Heater disconnected, analyser on the heater output, the loop's busy pin and the pin that marks the
over-temperature reading; the cycle cost of the float and the integer path, the jitter of the loop with
and without the CAN stream of the extruder, and the time from the over-temperature reading to the heater
output off with the bus down. Not written yet.
