# Mainsail Served by the Main Board Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A browser, or the device view of OrcaSlicer, opens `http://<board>` and gets Mainsail,
which works over the WebSocket of port 7125 (#184, #185, #186).

**Architecture:** A packer on the PC writes the files, gzipped one by one, into the image of the
`www` partition (ADR 0011). A portable `web::Files` reads the index of that image; the platform
maps the partition and serves it with a second `esp_http_server` on port 80.

**Tech Stack:** C++17, `esp_http_server`, `esp_partition_mmap`, Python 3 standard library, Unity.

**Spec:** `docs/superpowers/specs/2026-12-21-web-server-design.md` (delivery 3), ADR 0011.

## Global Constraints

- `CLAUDE.md` rules 1 to 8; vendor headers only under `targets/esp32s3/platform/`.
- The partition is written only with the machine stopped, from the PC.
- Two servers on core 0: files on 80, API on 7125. A fixed number of clients on each.
- Image format of the spike: header of 16 bytes (`VWWW`, version 1, count, start of data),
  entries of 128 bytes (path 84, content type 28, offset, size, raw size, CRC-32), data aligned
  to 4; little-endian.

## Calls of this plan, open to change

- Mainsail v2.20.0, newer than the v2.19.0 run in phase 0. It is not stored in the repository.
- The interface is loaded from the PC on its own, not with the firmware.
- Cache: files under `/assets/`, whose names carry a hash, are cached for a year; every other
  file is revalidated. A repeat load then asks for little.
- A path with no extension that is not in the image is answered with `index.html`; any other
  missing path is 404.
- An empty or damaged partition: the server starts and answers 404; the API is not affected.

## Review Focus

- An erased, half-written or damaged partition: no read outside it, no reset.
- A page load during a move: the move keeps every step and an e-stop from the page is taken.
- A path with a query string, such as `/index.html?v=1`, is found.
- A slow or vanished client of port 80 holds only the file server.
- The sockets of both servers together fit the limit of lwIP.

---

### Task 1: `web::Files`

**Files:**

- Create: `lib/web/include/vertex/web/Files.hpp`, `lib/web/src/Files.cpp`
- Test: `test/test_web_files/test_main.cpp`

**Interfaces:**

- Produces: `class Files` with `bool open(const uint8_t* image, size_t size)` and
  `bool find(const char* path, File& out) const`;
  `struct File { const uint8_t* data; size_t size; const char* type; bool immutable; };`
  `path` is the request target: the query is cut, `/` is `/index.html`.

- [ ] **Step 1: Write the failing tests**, on images built in the test:
  - `test_a_file_is_found_with_its_data_and_type`
  - `test_the_root_and_a_route_of_the_page_are_the_index`
  - `test_a_missing_file_with_an_extension_is_not_found`
  - `test_the_query_is_not_part_of_the_path`
  - `test_only_the_files_under_assets_are_immutable`
  - `test_an_erased_partition_is_not_opened` (all `0xFF`)
  - `test_an_entry_outside_the_image_refuses_the_image` (offset, size, offset + size wrapping)
  - `test_a_count_larger_than_the_image_holds_is_refused`
  - `test_a_path_or_type_with_no_terminator_refuses_the_image`
- [ ] **Step 2: Run** `pio test -e native-test -f test_web_files`. Expected: FAIL, header missing.
- [ ] **Step 3: Implement.** `open` checks every entry; `find` is a linear search.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat(web): read the index of the files of the interface (#184)`

### Task 2: the packer

**Files:**

- Create: `tools/pack_www.py` (from `spikes/moonraker-subset/tools/pack_www.py`),
  `tools/tests/test_pack_www.py`

**Interfaces:**

- Produces: `python tools/pack_www.py <directory or release .zip> <out.bin>`;
  `pack(files: dict[str, bytes]) -> bytes`. It replaces `config.json` with one that points
  Mainsail at port 7125 of the host that served the page, refuses an image over 4 MB and a path
  of 84 bytes or more.

- [ ] **Step 1: Read `config.json` and its use in the v2.20.0 release** (download from the GitHub
  release of `mainsail-crew/mainsail` into a new folder of the scratchpad) and confirm the keys
  that set the port with no host name.
- [ ] **Step 2: Write the failing tests:** header and entry of one file at their offsets; the data
  unpacks to the input; data aligned to 4; `config.json` replaced; over 4 MB refused; long path
  refused.
- [ ] **Step 3: Run** the tests of the checks. Expected: FAIL.
- [ ] **Step 4: Implement** with `gzip.compress(raw, 9, mtime=0)`.
- [ ] **Step 5: Run.** Expected: PASS; pack the real release and note the size.
- [ ] **Step 6: Commit** `feat(tools): pack the interface into the image of its partition (#184)`

### Task 3: the file server

**Files:**

- Create: `targets/esp32s3/platform/FileServer.hpp`, `FileServer.cpp`
- Modify: `targets/CMakeLists.txt`, `targets/esp32s3/main.cpp`, `sdkconfig.defaults`,
  `targets/esp32s3/platform/Bench.cpp`

**Interfaces:**

- Consumes: `web::Files`.
- Produces: `core::Status platform::startFileServer()`, called after `startWebServer`.

- [ ] **Step 1:** `CONFIG_LWIP_MAX_SOCKETS=16`; delete the generated `sdkconfig.esp32s3*`.
- [ ] **Step 2:** `FileServer.cpp`: map the `www` partition; `httpd`: port 80, `ctrl_port` 32769,
  core 0, priority of the caller, `max_open_sockets = 4`, `lru_purge_enable`, `uri_match_fn`
  wildcard, one `GET /*`. Each answer: the type, `Content-Encoding: gzip`, `Cache-Control`.
- [ ] **Step 3:** `!counters` of the bench image prints the lowest free internal heap since boot.
- [ ] **Step 4:** `main.cpp` prints `files failed` when it does not start.
- [ ] **Step 5: Build** both images, **run** `check_all.py` and `pio test -e native-test`.
- [ ] **Step 6: Commit** `feat(web): serve the files of Mainsail on port 80 (#184)`

### Task 4: documents

**Files:**

- Modify: `docs/architecture/storage.md`, `resources.md`, `overview.md`, `docs/phases/04-web.md`

- [ ] Correct them in the present tense: the image format and how it is written (`esptool
  write_flash 0x640000`), the second server and its sockets, the cache and missing-file rules.
- [ ] `check_all.py` passes; commit `docs: the interface served by the main board (#184)`

### Task 5: bench, after approval

The e-stop limit of #186 during a page load is 200 ms, the same, and is written in the issue first.

- [ ] Flash the `-bench` image and write the `www` image; no motion.
- [ ] #184: the browser connects and shows the state and position; the console shows no error
  that matters; OrcaSlicer shows the page.
- [ ] #185: home, jog each axis and one refused move from the page.
- [ ] #186: e-stop from the page during a move, and one during a reload of the page.
- [ ] Lowest free heap after two loads against the 56 KB of resources §3.
- [ ] Results in the issues and `04-web.md`.
