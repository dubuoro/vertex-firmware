# References

Unmodified copies of the vendor documents the design relies on, kept so a verification can be
repeated against the exact version it was made with. A file here is never edited. Every file has
an entry below with its source, its hash and its licence status; a file without an entry is
removed.

## BIGTREETECH EBB42 CAN V1.2-SCH.pdf

- **What:** the schematic of the toolhead board, EBB42 CAN v1.2 (STM32G0B1). The authority for
  the toolhead pins in [hardware](../architecture/hardware.md) section 2.
- **Source:** `bigtreetech/EBB` on GitHub, branch `master`, path
  `EBB CAN V1.1 and V1.2 (STM32G0B1)/EBB42 CAN V1.1 and V1.2/Hardware/BIGTREETECH EBB42 CAN V1.2-SCH.pdf`.
- **Upstream version:** last changed in commit `2b839d629b` (2026-01-27). The copy here was
  compared with `master` on 2026-11-08: same size (809,306 bytes) and same git blob
  (`54ff7e2c8b4ded027fe7d5c512d4dfc5ba310575`).
- **SHA-256:** `7b7bba4f2895975b947d4ac854020ed61fb59319c712f1b005deee61219e0570`
- **Licence:** none published. The vendor repository contains no licence file and its README
  states no terms, so the document is all rights reserved by default. The copy is kept for
  internal use in a private repository. Before this repository becomes public, replace the file
  with the link above and keep the hash in this entry.

## tmc2209_datasheet_rev1.09.pdf

- **What:** the TMC2209 datasheet, Rev. 1.09 / 2023-FEB-16 (Trinamic, an Analog Devices
  company), 86 pages. The authority for the STEP and DIR timing in
  [hardware](../architecture/hardware.md) section 3, which cites page 63 (timing) and page 74
  (clock).
- **Source:** supplied with the project. The document header names Analog Devices and Trinamic; the
  download location was not recorded, and an automated download from analog.com timed out on
  2026-11-08, so the copy was not compared with the published file.
- **SHA-256:** `1d9e8eed9ad2edc17b112c1d54e3c468c34102a629bc3dbf729828919a7b0893`
- **Licence:** none stated. The document carries no copyright notice or terms of use in the
  pages reviewed (1 to 5, 63, 74, 78, 79, 84 to 86). Free distribution by the vendor would not
  be a licence to redistribute, so the same rule applies as for the schematic: internal use in a
  private repository, and a link with this hash before the repository becomes public.
