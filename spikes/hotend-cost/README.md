# Hotend control cost spike (issue #21)

Throwaway code that answers whether the Cortex-M0+ of the toolhead (64 MHz, no FPU) can run the
hotend loop in single-precision float with the CAN link active, and how fast it can cut the heater by
itself (`CLAUDE.md` rule 3). The method is in the issue. **Nothing here is production code and nothing
here is the protection of phase 7**: the limits and the gains are those of the spike.

**The heater stays physically disconnected** in every run on the board. The thermistor input is driven
by a resistor or a potentiometer and the heater output is only read on the analyser. Flashing the board
needs approval for each run.

## Layout

| Path                           | What                                                                                      |
| ------------------------------ | ----------------------------------------------------------------------------------------- |
| `shared/hotend_math.hpp`       | The conversion of an ADC count, a PID and the raw-count cut-off, in float and in integers |
| `sim/hotend_sim.cpp`           | Host check of that math, step 1; no board; `--emit` writes `shared/ntc_table.hpp`         |
| `shared/ntc_table.hpp`         | The table of the integer path, generated                                                  |
| `tools/analyze_hotend.py`      | The reading of an analyser capture of the board's image, step 2                           |
| `tools/analyze_hotend_load.py` | The reading of a capture of step 3, the loop beside the step stream, in blocks            |

The images of the board are in `../can-link`: `toolhead_hotend` (mode 7, `targets/stm32g0/hotend_tool.cpp`) and
`toolhead_l3a_hotend` (mode 6 with the loop, step 3); both run the loop of `targets/stm32g0/hotend_loop.hpp` and
reuse that spike's clocks, watchdog and safe state.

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

`toolhead_hotend`, the toolhead alone with no CAN, **the heater physically disconnected** and a resistor
from PA3 to ground in place of the NTC:

- every 10 ms the count of PA3 is read and compared with the limits of the cut-off on the raw count (250 C,
  open sensor, short; a read that fails is a fault): the safety path, 100 Hz;
- every 10th sample a control iteration runs, in float or in integers, taking turns every 5 s, and its duty
  becomes a PWM of 100 ms on PB13. With a static reading far from the setpoint of 215 C the duty is
  saturated, so PB13 stays high and the cost is what is measured.

| Channel | Pin | Signal                                                                          |
| ------- | --- | ------------------------------------------------------------------------------- |
| D0      | PB3 | A mirror of the heater output PB13 (one store writes both)                      |
| D1      | PD3 | High from the count being read to the duty computed: the cost of an iteration   |
| D2      | PB4 | Rises where the safety compare finds a fault; falls when the count was good 1 s |
| D3      | PB9 | High while the integer path is on, low while the float path is                  |

**Procedure.** Flash `toolhead_hotend` over DFU with the heater disconnected and the 99 kOhm resistor in
place. Capture 30 s at 8 MHz (about 240 MB) for each resistor of the cost measurements (99 kOhm, 10 kOhm,
1 kOhm), and then one capture with the 99 kOhm in place, changed by hand to the 300 Ohm at about 10 s, back to
the 99 kOhm after a few seconds, and then the sensor left open and a short, for the cut-off. Read each with

```text
C:\Python313\python.exe tools\analyze_hotend.py C:\vertex-captures\<file>.bin 8000000
```

It prints, for each path, the width of an iteration and its share of the CPU, the jitter of the period, and
for each fault the time from the marker to the heater output off, with a bound on the worst case that adds the
sample period of 10 ms to the longest iteration. The ADC conversion is on no pin and is left out of the
bound. The firmware reports no count: the resistor in place is the one written down by hand. The jitter
with the CAN stream of the extruder active is step 3.

## Step 3: the loop beside the extruder's stream

`toolhead_l3a_hotend` is the image of the L3a (`../can-link`: the step stream over CAN, the receive path, the
stop deadline) with the same loop running in its main loop, so that the jitter of the loop, the PWM and the
cut-off are read with the load of the extruder on the core. The main board runs `main_l3a_pull` (or a longer
image) and the CAN is connected. **The heater stays physically disconnected** and a resistor replaces the NTC on
PA3. The PWM has a fixed duty of 50%, so that it has edges to time with a static reading; the PID still runs.

| Channel | Pin | Signal                                                              |
| ------- | --- | ------------------------------------------------------------------- |
| D0      | PB3 | A mirror of the heater output PB13                                  |
| D1      | PD3 | High from the count being read to the duty computed (one iteration) |
| D2      | PB4 | The STEP mirror of the toolhead                                     |
| D3      | PB8 | High while the step interrupt runs (PB3 is the heater mirror here)  |
| D4      | PB9 | The fault marker (the FDCAN interrupt's busy pin is not used here)  |

**Procedure.** Flash `toolhead_l3a_hotend` over DFU and reset the EBB42, with the main board on
`main_l3a_pull` and the CAN connected. Capture 100 s at 8 MHz (about 800 MB) while the runs of the main
board play, with the 99 kOhm in place and, for the cut-off, a change to the 300 Ohm by hand during a run, then:

```text
C:\Python313\python.exe tools\analyze_hotend_load.py C:\vertex-captures\<file>.bin 8000000
```

It prints the width of an iteration, the jitter of the period of the loop against the 10% the criterion proposes,
the spread of the high time of the PWM, the share of the core taken by the step interrupt, and the time from a
fault marker to the heater off (a fault that falls in a low phase of the PWM has nothing to time and is said so).
The criterion asks for ten minutes: a capture of that length needs a main-board image that plays longer than
the eight runs of `main_l3a_pull`, and about 2.4 GB at 4 MHz or 4.8 GB at 8 MHz.
