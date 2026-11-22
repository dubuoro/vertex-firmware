# Motion cycles spike (#20, #33)

Throwaway. Runs the planner and the generator of `spikes/motion-architecture`, compiled unchanged,
on the ESP32-S3 and counts CPU cycles with the cycle counter. It drives no pin and touches no
motor or heater; it needs only the main board on USB.

## What it measures

| Part | Question                                                                                         |
| ---- | ------------------------------------------------------------------------------------------------ |
| A    | Cost of load + add and load + add + compare on 32 and 64-bit values per element (#33)           |
| B    | Cycles per planner add and per block visit; full and incremental passes; passes every K adds    |
| C    | Cycles per generator fill of one 512 us buffer, float and integer, one axis and three axes      |

The timed regions run with interrupts off, so the figures are the cost of the code and not of the
interrupts of the system (experiment 8 of #22 measures those). The code runs from flash through
the instruction cache and each case warms up first, so the figures are for hot caches. The shaper
is not measured here; it is not needed before phase 10.

## Run

`pio run -e cycles` builds. Flashing the board needs approval (CLAUDE.md). After a boot the
console waits 3 s and prints `RESULT` lines, ending with `RESULT done`.
