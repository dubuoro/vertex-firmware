// The composition root of the main board (#74): it makes the platform of each seam, wires
// app::MainBoard by reference and runs its state task on core 0.
#include <atomic>
#include <cstdio>

#include "platform/Bench.hpp"
#include "platform/CanBus.hpp"
#include "platform/HaltNotifier.hpp"
#include "platform/MotionTask.hpp"
#include "platform/Network.hpp"
#include "platform/Platform.hpp"
#include "platform/StepOutput.hpp"
#include "vertex/app/MainBoard.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/core/FlashInterlock.hpp"
#include "vertex/core/assertion.hpp"

namespace
{

using vertex::core::Status;

// 5 s. The drivers and the step output are cut by the planner and the state task when the other
// stops (state §4), so this bounds only a hang of both, and is long enough for a flash erase.
constexpr vertex::core::Ticks WATCHDOG_TIMEOUT(10'000'000);
constexpr uint16_t DRIVER_SENSE_MILLIOHM = 110; // hardware §1.2
// At most one notice of dropped frames a second, so that a sustained overrun does not fill the
// console and push out the lines of the state.
constexpr vertex::core::Ticks DROP_NOTICE_PERIOD(2'000'000);

const char* stateName(vertex::core::TopState state)
{
    switch (state) {
    case vertex::core::TopState::Init:
        return "INIT";
    case vertex::core::TopState::Idle:
        return "IDLE";
    case vertex::core::TopState::Active:
        return "ACTIVE";
    case vertex::core::TopState::Error:
        return "ERROR";
    case vertex::core::TopState::Estop:
        return "ESTOP";
    }
    return "?";
}

// The second source of command lines, until the web server exists (#185): it says nothing.
class NoWebConsole final : public vertex::hal::IConsole
{
  public:
    bool readLine(char* /*out*/, size_t /*capacity*/) override { return false; }
    void writeLine(const char* /*text*/) override {}
};

} // namespace

// Runs in the main task, on core 0, where the CAN node has its interrupt (resources §2).
extern "C" void app_main()
{
    namespace platform = vertex::platform;

    // First: the enable line floats until it is driven (hardware §1.2).
    static platform::DriverEnable drivers;
    VERTEX_ALWAYS_ASSERT(drivers.init() == Status::Ok);

    // Static: they live as long as the board, and the step ring is 65 KB of internal RAM.
    static vertex::core::EstopLatch latch;
    static vertex::core::FlashInterlock interlock;
    static platform::StepOutput steps;
    platform::setAssertTargets(latch, steps);
    static platform::TickSource clock;
    static platform::Console console;
    static platform::DriverBus driver_bus;
    static platform::CanBus can;
    static platform::Watchdog watchdog;
    static platform::BoardReset reset;
    static platform::BlobStore store;
    static vertex::motion::Motion motion;

    VERTEX_ALWAYS_ASSERT(clock.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(console.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(driver_bus.init() == Status::Ok);
    can.setEstopTargets(latch, steps);
    VERTEX_ALWAYS_ASSERT(can.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(steps.init() == Status::Ok);
    // Not asserted: without its partition the read fails and the board says so in ERROR.
    (void)store.init();

    platform::setFlashInterlock(interlock);

    // Before the board starts, so that an assertion in its init is told too (#114).
    static std::atomic<uint32_t> passes{0};
    VERTEX_ALWAYS_ASSERT(platform::startHaltNotifier(can, latch, passes) == Status::Ok);

#ifdef VERTEX_BENCH
    // The bench environment (#106): the fault commands sit in front of the console.
    static vertex::bench::BenchFlash bench_flash;
    static vertex::storage::FlashGate bench_gate(bench_flash, interlock);
    static vertex::bench::BenchConsole bench_console(
        console, {can, bench_gate, latch, steps, motion, driver_bus});
    VERTEX_ALWAYS_ASSERT(bench_console.init() == Status::Ok);
    vertex::hal::IConsole& board_console = bench_console;
#else
    vertex::hal::IConsole& board_console = console;
#endif

    static NoWebConsole web_console;
    static platform::EndStops endstops;
    VERTEX_ALWAYS_ASSERT(endstops.init(steps) == Status::Ok);
    static vertex::app::MainBoard board(
        {clock, can, drivers, driver_bus, watchdog, reset, steps, store, board_console, web_console,
         latch, interlock, motion, endstops},
        {vertex::core::BUILD_ID, WATCHDOG_TIMEOUT, DRIVER_SENSE_MILLIOHM});

    char line[96];
#ifdef VERTEX_BENCH
    const char* const image = " bench";
#else
    const char* const image = "";
#endif
    std::snprintf(line, sizeof line, "vertex %08x%s", static_cast<unsigned>(vertex::core::BUILD_ID),
                  image);
    console.writeLine(line);
    if (platform::assert_record.magic == platform::ASSERT_MAGIC) {
        std::snprintf(line, sizeof line, "last assert %08x line %u",
                      static_cast<unsigned>(platform::assert_record.id),
                      static_cast<unsigned>(platform::assert_record.line));
        console.writeLine(line);
        platform::assert_record.magic = 0;
    }
    // Before the console takes a command: the radio may store its calibration (ADR 0014). A failure
    // leaves the board to the serial console.
    const Status network = platform::startNetwork();
    if (network != Status::Ok) {
        console.writeLine(network == Status::Rejected ? "net skipped after a reset" : "net failed");
    }
    const Status status = board.init();
    // After the board: its init() initializes `motion`, which nothing else may touch meanwhile.
    VERTEX_ALWAYS_ASSERT(platform::startMotionTask(motion, steps, clock, passes) == Status::Ok);
    std::snprintf(line, sizeof line, "init status %u", static_cast<unsigned>(status));
    console.writeLine(line);

    vertex::core::TopState shown = board.state();
    console.writeLine(stateName(shown));
    uint32_t dropped = 0;
    vertex::core::Tick dropped_at;
    for (;;) {
        board.poll();
        passes.fetch_add(1, std::memory_order_relaxed);
        if (can.droppedFrames() != dropped && DROP_NOTICE_PERIOD < clock.now() - dropped_at) {
            dropped_at = clock.now();
            dropped = can.droppedFrames();
            std::snprintf(line, sizeof line, "can rx dropped %u", static_cast<unsigned>(dropped));
            console.writeLine(line);
        }
        if (platform::networkNotice(clock.now(), line, sizeof line)) {
            console.writeLine(line);
        }
        if (board.state() != shown) {
            shown = board.state();
            console.writeLine(stateName(shown));
        }
        platform::sleepOneTick();
    }
}
