// The composition root of the main board (#74): it makes the platform of each seam, wires
// app::MainBoard by reference and runs its state task on core 0.
#include <atomic>
#include <cstdio>

#include "platform/Bench.hpp"
#include "platform/CanBus.hpp"
#include "platform/CardTask.hpp"
#include "platform/FileServer.hpp"
#include "platform/HaltNotifier.hpp"
#include "platform/MotionTask.hpp"
#include "platform/Network.hpp"
#include "platform/Platform.hpp"
#include "platform/SdCard.hpp"
#include "platform/StepOutput.hpp"
#include "platform/WebServer.hpp"
#include "vertex/app/MainBoard.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/core/FlashInterlock.hpp"
#include "vertex/core/assertion.hpp"
#include "vertex/web/Bridge.hpp"
#include "vertex_toolhead_image.h"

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
// From a restart asked by the web to the reset: its answer is on the wire by then.
constexpr vertex::core::Ticks RESTART_DELAY(400'000); // 200 ms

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

// The e-stop of the browser, from the server task.
void stopFromWeb()
{
    vertex::platform::cutOutputsNow(vertex::core::EstopReason::Console);
}

vertex::web::Snapshot snapshotOf(const vertex::app::MainBoard& board)
{
    vertex::web::Snapshot out;
    out.state = board.state();
    out.job = board.facets().job;
    out.homed_mask = board.facets().homed_mask;
    for (uint8_t a = 0; a < vertex::web::AXES; ++a) {
        out.position[a] = board.position(a);
        out.gcode_position[a] = board.position(a) - board.offset(a);
        out.axis_minimum[a] = board.config().axes[a].min_mm;
        out.axis_maximum[a] = board.config().axes[a].max_mm;
    }
    // The higher of X and Y, as the limits of a job are reported (ADR 0012).
    const vertex::core::AxisConfig& x = board.config().axes[0];
    const vertex::core::AxisConfig& y = board.config().axes[1];
    out.max_velocity = x.max_speed_mm_s > y.max_speed_mm_s ? x.max_speed_mm_s : y.max_speed_mm_s;
    out.max_accel = x.max_accel_mm_s2 > y.max_accel_mm_s2 ? x.max_accel_mm_s2 : y.max_accel_mm_s2;
    const auto hotend = board.hotendReading();
    out.hotend_c = hotend.celsius;
    out.hotend_power = hotend.power;
    out.hotend_target_c = static_cast<float>(board.hotendTarget());
    const auto bed = board.bedReading();
    out.bed_c = bed.celsius;
    out.bed_power = bed.power;
    out.bed_target_c = board.bedTarget();
    out.bed_max_target_c = board.bedHighestTarget();
    out.fan_speed = board.fanSpeed();
    out.speed_factor = board.speedFactor();
    out.flow_factor = board.flowFactor();
    out.absolute_coordinates = board.absoluteCoordinates();
    out.absolute_extrude = board.absoluteExtrude();
    const auto probe = board.probeInfo();
    out.probe = {probe.active, probe.z, probe.has_lower, probe.lower, probe.has_upper, probe.upper};
    const auto mesh = board.meshInfo();
    out.mesh.known = mesh.mesh != nullptr;
    if (out.mesh.known) {
        out.mesh.mesh = *mesh.mesh;
    }
    out.mesh.active = mesh.active;
    out.mesh.unsaved = mesh.unsaved;
    out.mesh.gains_unsaved = mesh.gains_unsaved;
    out.mesh.z_adjust = mesh.z_adjust_mm;
    out.mesh.offset_unsaved = mesh.offset_unsaved;
    out.mesh.revision = mesh.revision;
    for (uint8_t a = 0; a < 2; ++a) {
        out.mesh.area_min[a] = out.axis_minimum[a] + vertex::app::MeshProbe::INSET_MM;
        out.mesh.area_max[a] = out.axis_maximum[a] - vertex::app::MeshProbe::INSET_MM;
    }
    const auto job = board.jobInfo();
    out.job_view.result = board.jobResult();
    out.job_view.position = job.position;
    out.job_view.size = job.size;
    out.job_view.total_s = job.total_s;
    out.job_view.print_s = job.print_s;
    std::snprintf(out.job_view.file, sizeof out.job_view.file, "%s", job.file);
    std::snprintf(out.job_view.message, sizeof out.job_view.message, "%s", job.message);
    return out;
}

} // namespace

// Runs in the main task, on core 0, where the CAN node has its interrupt (resources §2).
extern "C" void app_main()
{
    namespace platform = vertex::platform;

    // First: the enable line floats until it is driven (hardware §1.2).
    static platform::DriverEnable drivers;
    VERTEX_ALWAYS_ASSERT(drivers.init() == Status::Ok);
    static platform::BedGate bed_gate;
    VERTEX_ALWAYS_ASSERT(bed_gate.init() == Status::Ok);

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
    static vertex::motion::Motion motion(platform::motionStore());
    static vertex::app::ExtrusionStream extrusion;

    VERTEX_ALWAYS_ASSERT(clock.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(console.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(driver_bus.init() == Status::Ok);
    can.setEstopTargets(latch, steps);
    can.setClock(clock);
    steps.setClock(clock);
    VERTEX_ALWAYS_ASSERT(can.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(steps.init() == Status::Ok);
    // Not asserted: without its partition the read fails and the board says so in ERROR.
    (void)store.init("config");
    // Nor this one: a board whose partition table has no `mesh` works without a stored one, and
    // says so.
    static platform::BlobStore mesh_store;
    (void)mesh_store.init("mesh");

    platform::setFlashInterlock(interlock);

    // For SAVE_CONFIG. Not asserted: without the partition the save fails and says so.
    static platform::Flash config_flash;
    (void)config_flash.init("config");
    static vertex::storage::FlashGate config_gate(config_flash, interlock);
    static platform::Flash mesh_flash;
    (void)mesh_flash.init("mesh");
    static vertex::storage::FlashGate mesh_gate(mesh_flash, interlock);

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

    static vertex::web::Bridge web(stopFromWeb);
    static platform::BedSensor bed_sensor;
    // Not asserted: a sensor that cannot be read is a fault the board stops on, and says.
    (void)bed_sensor.init();
    static platform::SdCard sd;
    // Before the board starts its watchdog: a card that does not answer takes its time to fail.
    if (sd.init() != Status::Ok) {
        console.writeLine("sd not mounted");
    } else if (sd.tries() > 1) {
        char line[] = "sd mounted on try 0";
        line[sizeof line - 2] = static_cast<char>('0' + sd.tries());
        console.writeLine(line);
    }
    static platform::CardTask card_files(web);
    if (card_files.init() != Status::Ok) {
        console.writeLine("sd not served to the web");
    }
    static platform::EndStops endstops;
    VERTEX_ALWAYS_ASSERT(endstops.init(steps) == Status::Ok);
    static vertex::app::MainBoard board(
        {clock,    can,   drivers,     driver_bus, watchdog,  reset,
         steps,    store, config_gate, mesh_store, mesh_gate, board_console,
         web,      latch, interlock,   motion,     endstops,  bed_sensor,
         bed_gate, sd,    &extrusion,  &extrusion},
        {vertex::core::BUILD_ID,
         WATCHDOG_TIMEOUT,
         DRIVER_SENSE_MILLIOHM,
         {VERTEX_TOOLHEAD_IMAGE, sizeof VERTEX_TOOLHEAD_IMAGE}});
#ifdef VERTEX_BENCH
    bench_console.setBoard(board);
#endif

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
    bool serving = false;
    if (platform::networkStarted()) {
        serving = platform::startWebServer(web, card_files, clock) == Status::Ok;
        if (!serving) {
            console.writeLine("web failed");
        }
        if (platform::startFileServer() != Status::Ok) {
            console.writeLine("files failed");
        }
    }

    platform::raiseStateTask(); // after the servers, which stay below the network

    vertex::core::TopState shown = board.state();
    console.writeLine(stateName(shown));
    uint32_t dropped = 0;
    vertex::core::Tick dropped_at;
    uint32_t lost = 0;
    bool restarting = false;
    vertex::core::Tick restart_at;
    for (;;) {
        board.poll();
        char path[vertex::gcode::PATH_CAPACITY];
        if (web.readStart(path)) {
            board.startFromWeb(path);
        }
        if (web.due(clock.now(), board.facets().job)) {
            web.publish(snapshotOf(board));
        }
        // With no server nobody takes the answers, and the loss is nothing to report.
        if (serving && web.lost() != lost) {
            lost = web.lost();
            std::snprintf(line, sizeof line, "web answers lost %u", static_cast<unsigned>(lost));
            console.writeLine(line);
        }
        if (web.restartWanted()) {
            restarting = true;
            restart_at = clock.now() + RESTART_DELAY;
        }
        if (restarting && !(clock.now() < restart_at)) {
            restarting = false;
            // A move or an update of the toolhead started since it was asked stops it: a reset
            // inside a command of the update leaves the bootloader deaf.
            if (board.state() != vertex::core::TopState::Active && !board.updating() &&
                board.facets().job == vertex::core::JobState::None) {
                reset.reset();
            }
        }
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
