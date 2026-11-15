# TMC2209 UART protocol (experiment 7A of issue #12)

Throwaway spike for the main board. The definition, the pass criteria and the measured results
are in issue #12 and in `docs/phases/00-spikes.md`. Nothing here can move a motor.

## Before you flash

Flashing needs approval for each run. The TMC2209 does not answer on the UART without VM, so the
motor supply (VM) must be on, 12 V on the bench (24 V in the final machine). `DRIVER_ENABLE` (GPIO 8, active low) is driven high before anything else
and stays high, so the driver outputs are off and the motors are free whatever is written. Do not
connect or disconnect a motor while the board is powered.

## What it does

1. Scans addresses 0 to 3 reading `IOIN` (the version byte of a TMC2209 is `0x21`), at several
   baud rates.
2. Reads `GCONF`, `CHOPCONF`, `PWMCONF`, `DRV_STATUS` and `GSTAT`, writes `PWMCONF` and reads it
   back, and checks that `IFCNT` rises by one per accepted write.
3. Sends a write with a wrong CRC and checks that neither the register nor `IFCNT` changes.
4. Runs 1,000 iterations of four transactions per driver at 115,200, 250,000 and 500,000 baud,
   counting every kind of failure and timing the reply.

The wire is one line: GPIO 18 (TX, through 1 kOhm) and GPIO 17 (RX, direct) to `PDN_UART`, so
every datagram comes back as an echo and is read together with its reply. The first failed reads
of each scan dump their bytes (`RAW`).

```text
pio run -e uart -t upload --upload-port COM5
python ../flash-storage/tools/log.py COM5 60 uart_log.txt SUMMARY
```

Opening the port resets the board, so start the logger right after the upload and not again, and
close a previous logger first (`COM5` is held by one process at a time).

## Limits

Item 5 of the definition (the same traffic with the step ring running) is not in this spike.
Which address belongs to which axis is not known from the UART alone.
