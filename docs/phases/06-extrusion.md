# Phase 6: Extrusion

Status: IN PROGRESS

## Scope

The extruder driven by the plan of the main board, pressure advance included. The exit criteria are
in [the plan](README.md). The report holds, so far, the measurements of #151 and #65; the other rows are
recorded in their issues.

## Measurements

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
