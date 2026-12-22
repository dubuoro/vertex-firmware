# Web Server on the Main Board Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A WebSocket on port 7125 of the main board serves `web::Session`: status, homing, jog,
console and e-stop from the network (#185, #186, #187).

**Architecture:** A portable `web::Bridge` is the `IMachine` of the session and the second console
of `app::MainBoard`, and crosses between the server task and the state task with no lock. The
platform owns only the sockets. One `Session` serves two clients and is touched by the server
task alone.

**Tech Stack:** C++17, `esp_http_server` of ESP-IDF, `core::SpscRing`, Unity.

**Spec:** `docs/superpowers/specs/2026-12-21-web-server-design.md` (delivery 2). Port 80 and
Mainsail are delivery 3 (#184).

## Global Constraints

- `CLAUDE.md` rules 1 to 8; vendor headers only under `targets/esp32s3/platform/`.
- A WebSocket is accepted only when its `Origin`, if it sends one, is the address of the board.
- A message over the size of the buffer closes the connection.
- A line crosses through a queue of one producer and one consumer; the snapshot crosses back
  without a lock that the state task could wait on.
- The e-stop does not wait in the line queue.
- Server on core 0, port 7125.

## Calls of this plan, open to change

- Two WebSocket clients at a time, such as the view of OrcaSlicer and a browser tab. A third one
  takes the place of the oldest, so that connections left by a lost network do not keep the next
  one out.
- The two share the web console: one script is under way at a time, the other client is answered
  `!! busy`, and the lines of the console are sent to both.
- The server task has the priority of the state task, so that a long answer does not preempt it.
- Message buffer 2,048 B; send and receive timeouts 1 s.
- Proposed limit of #186 with no page load: 200 ms from the request on the PC to the last STEP
  edge. It is written in the issue before measuring.

## Review Focus

- A stalled client (network gone, socket open): the state task goes on, an e-stop from a new
  connection is taken within the send timeout.
- An image with no `net_secrets.hpp`, or a network that failed to start: no server is started.
- A restart: the answer is sent before the chip resets, and a move started meanwhile stops it.
- An answer queue that is full: the loss is counted and printed on the serial console.
- A client that closes in the middle of a script: modes restored, the move under way goes on, and
  the other client keeps its subscription.

---

### Task 0: two clients in `web::Session`

**Files:**

- Modify: `lib/web/include/vertex/web/IMachine.hpp`, `lib/web/include/vertex/web/Session.hpp`,
  `lib/web/src/Session.cpp`
- Test: `test/test_web_session/test_main.cpp`

**Interfaces:**

- Produces: `Session::CLIENTS = 2`; `void receive(uint8_t client, const char* message, size_t
  length, ISink& sink)`; `void reset(uint8_t client)`; `void poll(core::Tick, ISink&)`
  unchanged; `void ISink::send(uint8_t client, const char* message, size_t length)`.
- The answer to a call goes to its client, also when the script ends later. A
  `notify_gcode_response` of a line of the board goes to every client; the `!! busy` of a refused
  script goes to the one that asked. Subscription and push time are of each client.

- [ ] **Step 1: Pass client 0 in the existing tests, then write the failing ones**
  - `test_each_client_gets_the_answer_of_its_own_call`
  - `test_a_script_of_the_second_client_is_busy_while_one_is_under_way` (the first one's script
    goes on; the second gets the error `!! busy`)
  - `test_a_line_of_the_board_goes_to_both_clients`
  - `test_each_subscriber_gets_its_own_objects`
  - `test_a_client_that_goes_away_leaves_the_other_subscribed`
  - `test_the_script_of_a_client_that_went_away_answers_nobody` (modes restored)
- [ ] **Step 2: Run** `pio test -e native-test -f test_web_session` from PowerShell. Expected: FAIL
  to compile.
- [ ] **Step 3: Implement:** arrays for `subscribed_` and `next_push_`, one `owner_` of the script.
  `reset` of a client that is not the owner clears only its subscription.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat(web): serve two clients of Mainsail (#185)`

### Task 1: `web::Bridge`

**Files:**

- Create: `lib/web/include/vertex/web/Bridge.hpp`, `lib/web/src/Bridge.cpp`
- Test: `test/test_web_bridge/test_main.cpp`

**Interfaces:**

- Produces: `class Bridge final : public IMachine, public hal::IConsole` with
  `explicit Bridge(void (*stop)())`. State-task side: `readLine`, `writeLine`,
  `void publish(const Snapshot&)`, `bool restartWanted()` (true once for each request),
  `uint32_t lost() const` (answers dropped). Server side: the `IMachine` methods.
- Lines: `SpscRing<Line, 4>`, answers: `SpscRing<Line, 16>`, `Line` holds `Session::LINE` chars.
- Snapshot: three buffers and one atomic index exchange (writer and reader each own one, the third
  is in flight), so neither side retries or waits.

- [ ] **Step 1: Write the failing tests**
  - `test_a_line_submitted_is_read_by_the_board_once`
  - `test_a_fifth_line_waiting_is_refused` (`submit` returns false)
  - `test_an_answer_written_is_taken_in_order`
  - `test_a_seventeenth_answer_is_dropped_and_counted` (`lost() == 1`)
  - `test_the_reader_sees_the_last_snapshot_published` (publish twice, read twice: second value
    both times; before any publish: `state == Init`)
  - `test_the_stop_calls_at_once_and_queues_nothing`
  - `test_a_restart_is_wanted_once`
- [ ] **Step 2: Run** `pio test -e native-test -f test_web_bridge` from PowerShell. Expected: FAIL,
  `Bridge.hpp` not found.
- [ ] **Step 3: Implement** the class.
- [ ] **Step 4: Run again.** Expected: PASS, 7 tests.
- [ ] **Step 5: Commit** `feat(web): cross between the server and the state task with no lock (#185)`

### Task 2: the origin check

**Files:**

- Create: `lib/web/include/vertex/web/Origin.hpp` (inline)
- Test: `test/test_web_bridge/test_main.cpp`

**Interfaces:**

- Produces: `bool originAllowed(const char* origin, uint32_t address)`; `address` in memory order,
  as `networkNotice` prints it.

- [ ] **Step 1: Write the failing test** `test_only_the_address_of_the_board_is_an_origin`, for the
  address 192.168.1.50: true for `""`, `"http://192.168.1.50"`, `"http://192.168.1.50:80"`; false
  for `"http://192.168.1.5"`, `"http://192.168.1.500"`, `"http://192.168.1.50.evil.com"`,
  `"https://192.168.1.50"`, `"null"`, and for any non-empty origin with `address == 0`.
- [ ] **Step 2: Run** the same test command. Expected: FAIL.
- [ ] **Step 3: Implement** by writing the two accepted strings with `snprintf` and comparing.
- [ ] **Step 4: Run.** Expected: PASS, 8 tests.
- [ ] **Step 5: Commit** `feat(web): accept a browser only from the address of the board (#185)`

### Task 3: the server and its composition

**Files:**

- Create: `targets/esp32s3/platform/WebServer.hpp`, `WebServer.cpp`
- Modify: `targets/esp32s3/platform/Network.hpp`, `Network.cpp`; `targets/esp32s3/main.cpp`;
  `targets/CMakeLists.txt`; `sdkconfig.defaults`

**Interfaces:**

- Consumes: `web::Bridge`, `web::originAllowed`, `web::Session`.
- Produces: `bool platform::networkStarted()`, `uint32_t platform::networkAddress()` (0 before an
  address), `core::Status platform::startWebServer(web::IMachine&, const hal::ITickSource&)`.

- [ ] **Step 1: `sdkconfig.defaults`:** `CONFIG_HTTPD_WS_SUPPORT=y`; delete `sdkconfig.esp32s3`
  and `sdkconfig.esp32s3-bench`.
- [ ] **Step 2: `Network`:** the two functions. `networkStarted()` is false in the image without
  secrets and after a failed or skipped start.
- [ ] **Step 3: `WebServer.cpp`:** `httpd_config_t`: port 7125, `core_id = 0`,
  `task_priority = uxTaskPriorityGet(nullptr)`, `stack_size = 8192`, `max_open_sockets = 3`,
  `lru_purge_enable`, both timeouts 1 s. One URI `/websocket`, `is_websocket`.
  - Handshake: read `Origin` (a header that does not fit is refused), check, take a free slot of
    the two, or else that of the oldest (`httpd_sess_trigger_close`, `Session::reset`).
  - Frame: length first; over 2,048 or not text returns `ESP_FAIL`; else `Session::receive`.
  - `close_fn`: `Session::reset` of the slot of that socket, if it has one; then `close(sockfd)`.
  - A periodic `esp_timer` of 20 ms queues `Session::poll` with `httpd_queue_work`, one at a time
    (atomic flag). The sink of an empty slot drops.
  - A send that fails closes that client.
- [ ] **Step 4: `main.cpp`:** replace `NoWebConsole` with a static `web::Bridge` whose stop is
  `platform::cutOutputsNow(core::EstopReason::Console)`. Start the server after
  `startMotionTask`, only if `networkStarted()`; a failure prints `web failed`. In the loop:
  publish the snapshot (state, facets, position, position minus offset, travel of `config()`,
  the higher of X and Y for velocity and acceleration); print `web answers lost %u` when
  `lost()` grows; on `restartWanted()`, reset 200 ms later, unless the state is then `Active`.
- [ ] **Step 5: Build** `pio run -e esp32s3 -e esp32s3-bench`. Expected: SUCCESS, no warning.
- [ ] **Step 6: Run** `python tools/check_all.py` and `pio test -e native-test`. Expected: pass.
- [ ] **Step 7: Commit** `feat(web): serve the WebSocket of Mainsail on port 7125 (#185, #186, #187)`

### Task 4: the client on the PC

**Files:**

- Create: `tools/web_client.py`, `tools/tests/test_web_client.py`

**Interfaces:**

- Produces: `python tools/web_client.py <address> status|script "<lines>"|stop|watch`; standard
  library only, sends no `Origin`. `encode_text(payload: str, mask: bytes) -> bytes` and
  `decode_frame(buffer: bytes) -> tuple[int, bytes, int] | None` (opcode, payload, bytes used).

- [ ] **Step 1: Write the failing tests:** round trip through both functions for payloads of 1,
  200 and 70,000 bytes (the three length forms of RFC 6455); `decode_frame` of a truncated frame
  is `None`.
- [ ] **Step 2: Run** the tests of the checks as `check_all.py` does. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat(tools): command the board over its WebSocket from the PC (#185)`

### Task 5: documents

**Files:**

- Modify: `docs/architecture/resources.md` (§1: the server task, its stack and the heap of
  `esp_http_server`), `docs/architecture/safety.md` (the e-stop of the browser),
  `docs/architecture/overview.md` (§2: `web::Bridge`), `docs/phases/04-web.md`

- [ ] **Step 1: Correct** the three documents in the present tense; add to "Built" of the report
  and replace the carried-forward point on the board's side of `IMachine` with what remains.
- [ ] **Step 2: Run** `python tools/check_all.py`. Expected: pass.
- [ ] **Step 3: Commit** `docs: the WebSocket server of the main board (#185)`

### Task 6: bench, each part only after approval

The limit of #186 is written in the issue first. Then, with the `-bench` image:

- [ ] Flash; the serial console shows the address; `status` answers. No motion.
- [ ] #185: `G28`, one long jog on each axis, one refused move, from the client.
- [ ] #186: `stop` during a long move; time from the request to the last STEP edge.
- [ ] #187: close the client, then drop the network, during a long move; step counts exact and the
  serial console answers.
- [ ] Results in the issues and in `04-web.md`.
