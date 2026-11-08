# Step-generation spike (issue #12)

Throwaway. The questions, candidates, pass criteria and safety rules are in the issue; results go
in the phase 0 report. One PlatformIO environment per experiment, outside `tools/check_all.py`.

## Experiment 1: LCD_CAM i80 bring-up (`pio run -e exp1`)

Prints over the board's USB console. Needs the owner's go-ahead to flash.

- Lanes: STEP X/Y/Z on GPIO 15/6/4, DIR X/Y/Z on 16/7/5 (`docs/architecture/hardware.md` 1.1).
  GPIO 8 (DRIVER_ENABLE) is held high, so the drivers stay disabled. GPIO 2 is the marker.
- Analyser: STEP and DIR of each axis, GPIO 8, GPIO 2 (channel map below). Start the capture when the board prints
  "capture starts in 10 s".
- Rate sweep (10, 5, 4, 2.5, 2, 1 MHz and 500 kHz): 32,736 ticks per rate with one pulse per axis
  period (X 100 us, Y 200 us, Z 400 us). Prints the divider pair, the measured rate, the quantised
  pulse width against 2 us, and expected against PCNT counts. The marker is high during each rate.
- Idle cases 1 to 8 at 1 MHz: stream ends or starves, last byte STEP low or high, output-always-on
  on or off. The marker pulses N times at the start of case N. Prints the pad levels at +20 ms,
  +320 ms, after stopping, and +620 ms.

### Capture and analysis

Analyser channels: D0 STEP_X, D1 DIR_X, D2 STEP_Y, D3 DIR_Y, D4 STEP_Z, D5 DIR_Z, D6 DRIVER_ENABLE
(GPIO 8), D7 marker (GPIO 2), plus ground. `sigrok-cli` with the `fx2lafw` driver; raw captures go
to `captures/` (ignored).

```text
python tools/capture.py 40 24000000      # start it, then reset the board
python tools/analyze_exp1.py captures/<file>.bin
```
