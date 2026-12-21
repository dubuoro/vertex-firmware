# Design: the network on the main board and what it writes to flash (#117, #183)

## Intent

Start Wi-Fi without breaking rule 2: no internal flash write while the machine moves.

## Findings (ESP-IDF 6.0.1, read in the sources)

- The Wi-Fi settings are stored in NVS while `CONFIG_ESP_WIFI_NVS_ENABLED` is set.
- The radio calibration is loaded and, when missing or invalid, stored in NVS by
  `esp_phy_load_cal_and_init`, which runs once per boot, at the first enable of the radio.
- The periodic PLL tracking (every 1000 ms) has no write in its open code. The routine it calls,
  `phy_param_track_tot`, is in a closed library.
- `CONFIG_LWIP_DHCP_RESTORE_LAST_IP` and the core dump to flash are off.
- `storage.md` gives the calibration data to the `phy_init` partition. The calibration goes to NVS;
  `phy_init` would hold the init data, which the build does not take from a partition.

## Approaches

1. Store nothing: full calibration at every boot, no NVS. No writer is left, and the boot is longer.
2. Keep the stored calibration: partial calibration at boot; the only known write is at boot, with
   the machine stopped.

It was decided on 2026-12-21 to take approach 2 and to verify on the bench that ESP-IDF writes
nothing after the boot.

## Design

- `CONFIG_ESP_WIFI_NVS_ENABLED=n` in `sdkconfig.defaults`. The calibration storage stays on.
- `tools/check_sdkconfig.py` fails if the Wi-Fi NVS or the restore of the DHCP address is on, with
  a test.
- The image calls `nvs_flash_init()` before the radio. A partition that cannot be read for its
  format is erased and initialised again: it holds only the calibration.
- The radio is started before the console accepts a move. Joining the network is not waited for.
- The credentials are in a header outside the repository. An image built without it starts no
  network, so CI builds as before.
- The flash wrapper counts the writes it lets through, beside the ones it refuses, and `!counters`
  of the bench image prints both.
- `docs/architecture/storage.md` states the writers that the network brings, and the row of
  `phy_init` is corrected.

## Verification

- Host: the test of `check_sdkconfig.py`.
- Bench, after approval: the count of writes is read after the boot and again after a long soak with
  motion and the network up; it has not changed and no write was refused. The first boot, with no
  stored calibration, is read as well.

## Not covered

- A write that does not pass the wrapper (ADR 0014: ROM functions and calls inside the defining
  object file).
- Reconnection policy and the HTTP server: the next designs of the phase.
