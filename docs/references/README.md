# References

The vendor documents the design relies on. They carry no licence to redistribute, so the
repository holds no copy of them: each entry gives the source and the hash of the exact file a
verification was made with, so that it can be repeated.

## BIGTREETECH EBB42 CAN V1.2-SCH.pdf

- **What:** the schematic of the toolhead board, EBB42 CAN v1.2 (STM32G0B1). The authority for
  the toolhead pins in [hardware](../architecture/hardware.md) section 2.
- **Source:** `bigtreetech/EBB` on GitHub, branch `master`, path
  [BIGTREETECH EBB42 CAN V1.2-SCH.pdf](https://github.com/bigtreetech/EBB/blob/master/EBB%20CAN%20V1.1%20and%20V1.2%20%28STM32G0B1%29/EBB42%20CAN%20V1.1%20and%20V1.2/Hardware/BIGTREETECH%20EBB42%20CAN%20V1.2-SCH.pdf).
- **Upstream version:** last changed in commit `2b839d629b` (2026-01-27). The verified file was
  compared with `master` on 2026-11-08: same size (809,306 bytes) and same git blob
  (`54ff7e2c8b4ded027fe7d5c512d4dfc5ba310575`).
- **SHA-256:** `7b7bba4f2895975b947d4ac854020ed61fb59319c712f1b005deee61219e0570`
- **Licence:** none published. The vendor repository contains no licence file and its README
  states no terms, so the document is all rights reserved by default.

## TMC2209 datasheet, Rev. 1.09

- **What:** the TMC2209 datasheet, Rev. 1.09 / 2023-FEB-16 (Trinamic, an Analog Devices
  company), 86 pages. The authority for the STEP and DIR timing in
  [hardware](../architecture/hardware.md) section 3, which cites page 63 (timing) and page 74
  (clock).
- **Source:** published by Analog Devices on analog.com. The download location of the verified file
  was not recorded, and it was not compared with the published one.
- **SHA-256:** `1d9e8eed9ad2edc17b112c1d54e3c468c34102a629bc3dbf729828919a7b0893`
- **Licence:** none stated. The document carries no copyright notice or terms of use in the
  pages reviewed (1 to 5, 63, 74, 78, 79, 84 to 86). Free distribution by the vendor is not a
  licence to redistribute.
