# Phase 6: Extrusion

Status: DONE

## Scope

The extruder driven by the plan of the main board, pressure advance included. The exit criteria are
in [the plan](README.md). The heaters, the input shaper and a step pulse made by the timer in
hardware were not part of the phase, and every bench run was made with no filament.

## Built

- The `E` word reaches the plan: absolute and relative extrusion, `G92 E` and a move of the extruder
  alone (#227, [ADR 0026](../adr/0026-e-follows-the-block.md)).
- The main board sends the steps of `E` over CAN as anchors and segments, and the toolhead plays them
  on its own timer. The toolhead keeps a map between the clock of the main board and its own (#229,
  [extrusion](../architecture/extrusion.md)).
- A move with `E` is refused while the map is not locked, and the loss of the map stops a print that
  extrudes (#237).
- The toolhead sets up its TMC2209 with the currents of the main board and enables it with the other
  drivers (#228). It reads the driver every 100 ms and disables one that lost its setup (#241).
- `M900 K` and `SET_PRESSURE_ADVANCE` set the pressure advance, held at
  `pressure_advance_max_s` (#230, [ADR 0027](../adr/0027-pressure-advance-window.md)). The
  configuration blob is version 4.
- The smoothed `E` is taken in whole samples of 4 ms (#248,
  [ADR 0028](../adr/0028-samples-of-the-advance.md)).

## Measurements

All runs on `-bench` images, 2026-12-24.

### E against XYZ (#229, tick of #67)

Build `0x78CDF3CF`, extruder driver disabled. Every STEP edge of the extruder against the matching
edge of STEP_X, analyser at 8 MHz, limit of 100 us.

| Move                 | Steps of X and of E | E after X, min / mean / max (us) |
| -------------------- | ------------------- | -------------------------------- |
| X 41.85, E 8, F600   | 3,348               | 13.75 / 15.38 / 17.00            |
| Back, F600           | 3,348               | 14.12 / 15.65 / 17.38            |
| X 167.4, E 32, F9000 | 13,392              | 9.38 / 17.04 / 22.25             |
| Back, F9000          | 13,392              | 9.00 / 16.74 / 22.12             |

The segment tick is that of [time](../architecture/time.md), 0.5 us, on both boards.

### Extruder driver (#228, #241)

- Build `0x2523F0CD`: the driver read back 1/16 microstep, the internal current reference and the
  hold current of 300 mA. The shaft turned both ways, positive `E` pushing filament, held after the
  moves and was free after `M84`.
- Build `48551f39`: five moves of `G1 E300 F1800` and five minutes at rest gave no false report of a
  lost driver.
- A real loss of the driver was not produced: cutting the motor supply also stops the MCU of the
  toolhead. The detection is checked on the host alone.
- Not measured: the motor current.

### Stops (#231)

Build `0x2523F0CD`, a move of X 146.475 with E 28, 11,718 steps each, analyser at 4 MHz. The limits
were written in #231 before the run.

| Case                         | Measured                                               | Limit                    |
| ---------------------------- | ------------------------------------------------------ | ------------------------ |
| Pause and resume             | Held 17 us apart, resumed 15 us apart, all steps made  | 100 us, equal counts     |
| `M112`                       | Last edges 16 us apart                                 | 100 us                   |
| E-stop of the toolhead       | No step after its LED lit, the last ones 0.9 ms before | E 1 ms, X 10 ms after    |
| CAN wires pulled, power kept | E ended 240 ms before X, no later step                 | At least 150 ms before   |
| Reset of the main board      | E ended 18.8 ms after X                                | 0 to 25 ms               |
| Reset button of the toolhead | E ended 252 ms before X, no later step                 | X at most 400 ms after E |

- A first pause with unequal counts of X and E ended 1.6 ms apart. The host reproduces it: the planned
  time of a step of E stands up to one step from the position of X, and it does not add up. A skew is
  read with equal counts.
- Not measured: the deadline of 20 ms with the wires pulled (no channel on the bus).

### Longest pass of the toolhead (#232)

Build `0x2523F0CD`, `G1 E300 F1800` (12,555 steps/s). The margin of 10 ms was written before the run.

- 305 us; 3.7 ms in a run with a read of the driver registers inside it. 1.3 ms in the run of #241,
  with the driver watched.
- 18 ms in the pass of the boot, which holds the setup of the driver.
- The watchdog stays at 100 ms.

### Cost of pressure advance on the main board (#151)

`-bench` images of `9a82d55` (build ID `c6bd3bc5`) on both boards, 2026-12-24. X, Y and Z motors
unplugged, the extruder turning with no filament. Temporary limits of 500 mm/s on X and Y, 100 mm/s
on Z and 60 mm/s on the extruder. One run of each case. Figures of `!fill`; a share is the time over
`fills` times 512 us, on core 1.

- Long move: `G1 X800 Y800 Z160 E45 F60000`, the three axes at 40,000 steps/s.
- Short segments: 2,000 moves `G1` of 0.5 mm on X with `E0.025` at `F12000`.

| Path           | `K` | Longest fill | Fill | Motion task | Both  | Longest pass of the motion task |
| -------------- | --- | ------------ | ---- | ----------- | ----- | ------------------------------- |
| Long move      | 0   | 102 us       | 9.3% | 6.4%        | 15.7% | 3,354 us                        |
| Long move      | 0.1 | 101 us       | 9.2% | 15.1%       | 24.3% | 3,033 us                        |
| Short segments | 0   | 26 us        | 4.2% | 26.3%       | 30.5% | 1,202 us                        |
| Short segments | 0.1 | 26 us        | 4.2% | 42.5%       | 46.7% | 1,885 us                        |

- **Pressure advance leaves the fill as it was.** Its cost is in the motion task: 8.7 points on the
  long move and 16.2 points on the short segments.
- The fill is within its budget of 30%. The fill and the motion task together are within the 60% of
  the core in the four runs. The rest of the load of core 1 was not measured in them.
- No run ended in an e-stop, so no underrun occurred.
- The longest pass of the long move is not of the advance: it was longer with `K=0`.
- Not measured: segments shorter than 0.5 mm, a speed above 200 mm/s on short segments, and the
  input shaper, which is of phase 10.

### Depth of the segment queue of the toolhead (#65, #248)

`-bench` images, both boards, no filament, 2026-12-24. The queue holds 32 entries; `dry` counts the
start of each run. The skew is E against X on the analyser, with a limit of 100 us.

| Run                               | Build ID   | Time    | `max` | `dry` | Skew    | Stops      |
| --------------------------------- | ---------- | ------- | ----- | ----- | ------- | ---------- |
| E alone, `F1800`                  | `736fbc92` | 600.6 s | 21    | 1     | < 24 us | none       |
| Short segments, `K=0.1`, before   | `736fbc92` | -       | -     | -     | -       | queue full |
| Short segments, `K=0.1`, with fix | `282ebb77` | 301.6 s | 16    | 1     | < 25 us | none       |

- The short segments were `G1` of 0.5 mm on X with `E0.025` at `F12000`, in strokes of 200 mm, with
  the motors connected.
- The stop was #248: while the speed of E changed, a segment went out about every millisecond. The
  smoothed E is now taken in whole samples of 4 ms ([ADR 0028](../adr/0028-samples-of-the-advance.md)).
- No frame was dropped on reception (`th rx dropped 0`) in either complete run.

## Bugs found

In the review, before the bench:

- `M82` and `M83` passed a held line, and a brake with a full sink ended short (#227).
- A deadline that expired during the arming left a step marked as armed, and a pulse could follow a
  late deadline (#229).
- The toolhead could enable the driver with the link down or a stop latched (#228).
- The report of a lost driver could be replaced by a later one (#241).
- A step of `E` could be lost or held back at the hand-over to the advance (#230).

On the bench:

- Short segments with advance filled the queue of the toolhead and stopped it (#248).

## Architecture changes (deltas applied to docs/architecture/)

- `extrusion.md`: the stream, the player, the driver and the advance.
- `link.md`: the clock map and the frames of the extruder.
- `configuration.md`: blob version 4 and the pressure advance ceiling.
- `time.md`, `hardware.md`, `safety.md`, `state.md`: the tick across the boards, the pins of the
  extruder and the stops of the stream.

## Carried forward

- The cost of the input shaper (#151, phase 10).
- A step pulse made by the timer in hardware (#66) and the gate of the flash writes of the toolhead
  (#118).
- The residual of the clock map on the two boards is not measured, so the unlock at 20 us stands on
  no measurement (#237).
- The motor current of the extruder and a run with filament are not measured.
- A brake of more than 8 parts with the sink full still ends short (`Motion.cpp`).
