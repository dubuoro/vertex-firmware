# 0011. The files of the web interface: a 4 MB partition, gzipped one by one, read through the cache

Status: Proposed
Date: 2026-11-22
Related: #27, #25, [ADR 0009](0009-flash-layout.md), [storage](../architecture/storage.md),
[phase 0 report](../phases/00-spikes.md)

## Context

The interface is Mainsail, served by the main board (the scope of the project is an interface that is
compatible enough with Moonraker for Mainsail). The release used in the spike, v2.19.0, is 193 files, 9.97 MB
raw and 3.09 MB with each file gzipped. A flash write suspends both cores, so it is made only while the machine
is stopped (rule 2); a read through the cache does not. The files must be available when the machine prints and
without a card. Measured in the web spike (the phase 0 report, "Moonraker subset"):

- The 3.1 MB were written into a `www` partition of 4 MB from a PC in 20 s, with the machine stopped, and mapped
  with `esp_partition_mmap`.
- With the three axes stepping at R for 900 s, 193 files were fetched from the partition by four connections, 8
  times: each time 4.5 to 5.6 s (541 to 673 KB/s), the CRC of every answer equal to the packed image, none lost.
  The step stream was as exact as without the files: PCNT equal, no descriptor error, lookahead floor 63 of 64, the
  fill interrupt at the same 44.2 us mean and the same 8.6% of core 1.
- Mainsail served by the board, in a browser, loaded in about 1 s and worked with the API on the board. This was
  seen by a person; there is no screenshot.

Alternatives considered:

- **The SD card:** an update is a copy of files and no flash is used. But the interface then depends on the card of
  the job in progress, the 193 requests of a page compete with the reads of the G-code (#23 left open how an upload
  and a print share the card), and a card that fails during a print takes the interface away when it is needed.
  It was not measured.
- **Inside the application image:** 1.3 MB of firmware and 3.1 MB of files do not fit in a slot of 3 MB, and the
  files would be kept twice.
- **A `www` of 2 MB, as proposed in ADR 0009:** it does not hold the files.

## Decision

It was decided on 2026-11-22 that the files of the interface are in a `www` partition of 4 MB: each file gzipped
and served with `Content-Encoding: gzip`, an index of fixed entries (path, content type, offset, size, CRC-32) in
front of the data, the partition mapped and read through the cache. It is written only while the machine is
stopped.

## Consequences

- The interface needs no card and is served while a job runs. 4 MB of the 7.75 MB left by ADR 0009 are used and
  3.75 MB stay unassigned; the image is 74% of the partition, which leaves room for a release 25% larger.
- ADR 0009 and `storage.md` carry the partition at 4 MB.
- The HTTP server of the IDF serves one request at a time. The largest file took 1.1 to 1.3 s to send, and in that
  time the other requests and the pushes to the clients of the API wait. The answer time of the API during a page
  load was not measured.
- An update of the interface is a write of 3.1 MB that has no second copy: a loss of power in the middle leaves the
  interface broken until it is written again, and the API and the safety of the machine are not affected. The write
  was made from a PC; it was not made over the network, nor cut.
- The files were sent with no cache header so that every load was a full one; with a cache a repeat load asks for
  little. Not decided: the cache headers, how an interface release reaches the partition (with the firmware or on
  its own), and whether a file that is not in the image (the theme and the optional files Mainsail asks for) is a 404.
- It would be revisited if the wait of the API during a page load is felt, if the update of the interface has to
  survive a cut of power, or if a release of Mainsail outgrows 4 MB.
