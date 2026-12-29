# Storage

What the main board keeps in its 16 MB of flash and on its SD card, how an update rolls back, and how a print state
survives a power cut without a flash write while the machine moves. This document is the design as it
is now; the reasoning and the measurements are in [ADR 0009](../adr/0009-flash-layout.md) and the
[phase 0 report](../phases/00-spikes.md) (#25). The cuts of the measurements are resets of the chip,
not a loss of power.

## 1. Partitions

| Partition  | Size  | Holds                                                      |
| ---------- | ----- | ---------------------------------------------------------- |
| `nvs`      | 32 KB | The radio calibration                                      |
| `otadata`  | 8 KB  | Which OTA slot boots and its state                         |
| `phy_init` | 4 KB  | Radio init data, not used: the image carries its own       |
| `coredump` | 64 KB | The core dump of a crash                                   |
| `config`   | 8 KB  | The two copies of the machine configuration, a sector each |
| `resume`   | 64 KB | The log of the print state                                 |
| `ota_0`    | 3 MB  | An application image                                       |
| `ota_1`    | 3 MB  | The other application image                                |
| `www`      | 4 MB  | The files of the web interface, gzipped one by one         |
| `mesh`     | 8 KB  | The two copies of the bed mesh, a sector each              |

The offsets are in `partitions.csv`; 5.74 MB are unassigned. There is no factory application: the rollback is the second OTA slot. A test
image of 1.26 MB takes 40% of a slot. The `config` partition is a proposal (§6). The files of `www` are
read through the cache and written only while the machine is stopped ([ADR 0011](../adr/0011-web-interface-files.md)).

The image of `www` is a header of 16 bytes (`VWWW`, version 1, number of files, start of the data),
an index of 128 bytes a file (path 84, content type 28, offset, size, raw size, CRC-32) and the
gzipped files, aligned to 4; it is little-endian. `tools/pack_www.py` makes it from a release of
Mainsail, v2.20.0, and points the interface at port 7125 of the address that served it. It is
written from a PC, apart from the firmware, with `esptool write_flash 0x640000 <image>`. An erased
partition, or one whose index does not fit it, is served as empty. The CRC of a file is not checked
on the board: after a write cut in the middle, a browser can keep a broken asset until a reload that
skips its cache.

## 2. Update and rollback

A new image is written to the other OTA slot, checked, and made the boot slot. It must confirm itself
after it boots; if it resets or aborts before it does, the boot returns to the old slot and marks the
new one `aborted`. Copying the running image takes 2.65 s into a blank slot and 3.2 to 5.3 s into a
slot that holds an image, the erase being the long part.

## 3. The machine configuration

The blob and its two copies are in [configuration](configuration.md) §2. Each copy is in a sector of
`config`, so an erase of one never touches the other. A save is an erase of the sector that does not
hold the newer copy and a write of the blob into it: a sector erase takes 18.7 ms (26.5 ms at the
99th percentile) and the write of a record of 64 bytes at most 10.2 ms, with the machine stopped. The
write of a blob of 179 bytes was not measured.

## 4. The print state

A record of 64 bytes with a CRC-32, written into a log of 1,024 slots in `resume`, the newest valid
record winning. Reading the whole log at boot takes 10.8 ms. The worst save is an erase of the sector
that opens (1 record in 64) and a write: about 37 ms.

## 5. The rule for writes

Both cores are suspended during an internal flash write or erase, so nothing is written while the
machine moves ([CLAUDE.md](../../CLAUDE.md) rule 2). The configuration, the bed mesh and the print
state are saved with the machine stopped, the last at a pause or a change of layer. The gate of the bed
is low during a write ([safety](safety.md) §2). Every write of the firmware passes through
`storage::FlashGate`. On the main board the ESP-IDF write and erase functions take the same lock, so
a write that ESP-IDF makes on its own is refused during motion; the wrap reaches neither the ROM
functions nor a call made inside the object file that defines the function
([ADR 0014](../adr/0014-flash-write-gate.md)).

With the network on, the write expected from ESP-IDF is the radio calibration into `nvs`: at the
first start of the radio of a boot, when none is stored or the stored one is invalid, and before the
console takes a command. The start of `nvs` also writes when it recovers from an interrupted write
or erases a partition of another format. A boot that is reset while the radio starts is followed
by one that starts no network, so that an abort there does not repeat for ever. That no write follows the boot is not measured (#117). The
Wi-Fi settings and the DHCP address are not stored, and `tools/check_sdkconfig.py` fails if either
is turned on. The periodic tracking of the radio is in a closed library; a write by it during motion
through the ESP-IDF functions would be refused and counted.

## 6. Not decided

- Whether secure boot and flash encryption are used. Both burn eFuses and are irreversible, and both
  grow the bootloader, so the offset of the partition table may have to move. Encryption writes in
  blocks of 16 bytes aligned to 16, and `nvs` needs its own encryption.
- The `config` partition and where the toolhead keeps its own configuration (#24).
- A real power cut, an image different from the running one, and a print state written while the
  planner is running: none was measured.

## 7. The SD card

A FAT card on SPI2 at 20 MHz ([hardware](hardware.md)) holds the files of jobs. It is mounted at
boot, in three tries at most, and the console says on which one when not the first; with no card, or
one that does not mount, it says `sd not mounted`, the board works without it and a job ends with
`read failed`. A card put in later is seen after a restart. A task of
its own reads a file ahead into 4 KB, so that no other task waits for the card. The job writes nothing
to the card.

## 8. The files of the card

Mainsail lists the folders of the card, makes folders, uploads and downloads files, and deletes,
renames and moves files and folders. One task on core 1 does all of it, over `hal::ICardStore`, so
that neither the state task nor the server that reads the e-stop waits for the card. The server hands it each upload and download, as an asynchronous request,
and each call on the files; the session queues up to 64 calls, one under way at a time, and they go
on during a transfer. One transfer is served and five wait, as a browser asks for up to six pictures
at once; a further one is refused.

- A path has at most 95 characters from the root of the card, with no `..`, backslash, quote or
  control character. Names that start with a point are not listed and are not uploaded.
- An upload is written to `.upload.part` and renamed when whole, over a file of that name. A cut, a
  refusal or a write error removes it. A reset leaves it, and the next upload writes over it.
- A client that asks with `Expect: 100-continue` is told to go on as soon as its headers are read.
- A transfer of under 10 KB in 10 s is cut, as it holds the turn of the others.
- An upload is taken, and a download sent, at 150 KB/s at most: the card task waits between pieces,
  since core 0 has no time left for an upload at full speed ([resources](resources.md) §3).
- An upload with `print` is started once saved, as the print button does. When the machine refuses
  it the file stays and the console tells; with the console busy the start is dropped.
- A download is `GET /server/files/gcodes/<path>`. One that fails is closed short of its size.
- A folder is deleted with all it holds, and only when the call has `force`. A failure keeps what is
  left. Nothing is moved over a name that is there, nor a folder into itself.
- FatFS locks what is open (`CONFIG_FATFS_FS_LOCK`): a file being read is not deleted or renamed.
- During a job every change is refused; an upload, or the delete of a folder, under way when one
  starts ends there. Listing and download go on.
- A folder is answered in one message of up to 32 KB; one that does not fit is an error.

The date of a file is that of its upload. The clock is set by SNTP from `pool.ntp.org` once the network is up,
and serves the dates alone; the zone is UTC-3, as FAT holds local time. Nothing waits for it: a file
written before an answer, or with no internet, has a date of 1980.

The list and `server.files.metadata` also say the estimated time, the settings and the pictures that the slicer
wrote in the comments of a file:

- A catalog in PSRAM holds them for up to 512 files, from the boot on. A list enters the files it finds
  and opens none. An upload or a delete drops what it changes, a move keeps it under the new name, and
  a file of another size or date is read again. With the catalog full, a further file is listed
  without them.
- With nothing else to do and no job, the card task reads one unknown file every 100 ms and tells the
  clients with `modify_file`. A metadata call reads an unknown file at once, during a job too.
- The head of a file is read to its first command, 256 KB at most, and its last 64 KB are read whole.
  The time is `estimated printing time (normal mode)`, or the `;TIME:` of Cura in the head.
- The settings are those of the tables in `Metadata.hpp`, in the words of OrcaSlicer: heights, layers, nozzle,
  temperatures of the first layer, filament and slicer. Of a list of extruders the first is taken. What a
  file does not say, or says as 0, is left out. A byte that is not UTF-8 is told as `?`.
- PNG and JPG pictures are taken, one of 30 to 64 pixels a side and one larger. A file with no small one
  offers the large one as 48x48 too, since Mainsail takes its icon from those sizes alone.
- A picture is `GET /server/files/gcodes/<folder>/.thumbs/<id>`, decoded from the G-code as it is sent.
  Nothing is written to the card. It goes between the pieces of a longer transfer, at the same rate, and
  counts as 15 KB at the least: 10 pictures a second.
- A list that does not fit is sent without the settings, from about 45 files of OrcaSlicer on, and then
  without the time and the pictures, from about 100. The answer is not made larger: it goes in one message,
  which a client has 100 ms to take ([resources](resources.md) §1).

## 9. The bed mesh

A blob of 234 bytes in the form of that of the configuration ([configuration](configuration.md) §2):
the points a side, where the grid starts and ends, 49 offsets, those not used as zero, and the Z offset. It has two
copies, a save goes to the one that is not in use, and is read back. A blob of no points says that there
is no mesh. `SAVE_CONFIG` writes it, with the heaters on and with no reset
([ADR 0041](../adr/0041-bed-mesh-saved-with-the-heaters-on.md)). The answer comes in 31 to 32 ms,
measured cold and hot. A board whose partition table has no `mesh` says `// bed mesh: no storage` at boot and works
without a stored mesh.

## 10. The settings of the interface

The `mainsail` namespace of Moonraker's database, the layout of the dashboard with it, is one JSON
object of 32 KB at most in PSRAM, read and changed by dotted key. It is kept on the card as
`.mainsail.json`, neither listed nor uploaded for the point of its name; the other namespaces keep
nothing.

- It is read at boot, before the web server starts. A file that is missing, cut or not one object is
  read as an empty one.
- A change is written 2 s after the last one, and during a job when it ends. The card task writes a
  temporary file of its own, `.mainsail.tmp`, as an upload may be under way, and renames it; a
  temporary file left alone by a cut is read at boot.
- A write that fails is told on the console once, and the next change tries again. With no card a
  change lasts until the restart.
- A message of the browser over 2 KB closes the connection and one of more than 128 JSON tokens is
  refused, so the restore of a whole backup of the interface does not fit.
