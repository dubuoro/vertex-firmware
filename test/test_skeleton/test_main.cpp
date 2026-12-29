// Host test of the walking skeleton (#30): both boards in one process on the virtual CAN bus, a
// fake clock, the fake step output and a fake console. Boot to IDLE, the version handshake, one
// move from a console line counted in step edges, and the e-stop in every direction it can come.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <unity.h>

#include "../../targets/host/platform/AssertFailed.hpp"
#include "../../targets/host/platform/Fakes.hpp"
#include "../heap_trap.hpp"
#include "../test_toolhead_update/FakeKatapult.hpp"
#include "vertex/app/ExtrusionStream.hpp"
#include "vertex/app/MainBoard.hpp"
#include "vertex/app/MeshBlob.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/proto/Messages.hpp"
#include "vertex/proto/StepSegments.hpp"
#include "vertex/proto/Tmc2209.hpp"
#include "vertex/storage/MachineConfigBlob.hpp"
#include "vertex/toolhead/Toolhead.hpp"
#include "vertex/web/Session.hpp"

using namespace vertex;
using core::EstopReason;
using core::Status;
using core::TopState;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint32_t VERSION = core::BUILD_ID; // the value an image carries, from the same source
constexpr uint32_t STEP = 20'000;            // 10 ms of ticks for each pass of the loop

core::MachineConfig validConfig()
{
    const core::AxisConfig axis = {80.0F, false, 0.0F,  220.0F, 300.0F, 3000.0F,
                                   880,   440,   25.0F, 5.0F,   4.0F};
    const core::HeaterConfig heater = {3950.0F, 100'000.0F, 20.0F, 1.0F, 100.0F};
    core::MachineConfig c = {};
    for (core::AxisConfig& a : c.axes) {
        a = axis;
    }
    c.bed = heater;
    c.bed_max_temp_c = 110.0F;
    c.hotend = heater;
    c.extruder_steps_per_mm = 400.0F;
    c.extruder_run_current_ma = 600;
    c.extruder_hold_current_ma = 300;
    c.extruder_max_speed_mm_s = 30.0F;
    c.extruder_max_accel_mm_s2 = 1000.0F;
    c.extruder_max_jump_mm_s = 5.0F;
    c.pressure_advance_max_s = 0.1F;
    return c;
}

constexpr uint32_t TOOL_IMAGE_BYTES = 600;
const uint8_t TOOL_IMAGE[TOOL_IMAGE_BYTES] = {0x00, 0x40, 0x00, 0x20, 0xC1, 0x28, 0x00, 0x08};

// The steps of E that left `motion`, signed, on their way to the stream.
struct ERecorder final : motion::IExtrusionSink
{
    explicit ERecorder(app::ExtrusionStream& to) : stream(to) {}
    app::ExtrusionStream& stream;
    int32_t steps = 0;
    bool full = false;
    std::vector<uint64_t> taken; // the stream ticks, as pushed

    Status push(const uint64_t* ticks, uint32_t count, int8_t dir) override
    {
        if (full || stream.push(ticks, count, dir) != Status::Ok) {
            return Status::Rejected;
        }
        steps += dir * static_cast<int32_t>(count);
        taken.insert(taken.end(), ticks, ticks + count);
        return Status::Ok;
    }
    void endRun() override { stream.endRun(); }
    void abort() override { stream.abort(); }
};

constexpr uint32_t TOOL_AHEAD = 1000000; // the toolhead booted half a second earlier

// Both boards and everything they stand on. The main board is node a of the bus, the toolhead b.
struct Rig
{
    explicit Rig(uint32_t tool_version = VERSION, bool with_config = true,
                 uint32_t image_bytes = TOOL_IMAGE_BYTES)
        : main_dog(clock), endstops(steps), tool_dog(tool_clock),
          main({clock,      bus.a(),    main_drivers, tmc,        main_dog,   main_reset,
                steps,      store,      flash,        mesh_store, mesh_flash, console,
                web,        main_latch, interlock,    motion,     endstops,   bed_sensor,
                bed_heater, job_file,   &extruded,    &stream},
               {VERSION, core::Ticks(2'000'000), 110, {TOOL_IMAGE, image_bytes}}),
          tool({tool_clock, bus.b(), extruder, tool_dog, tool_reset, tool_boot, tool_latch,
                tool_steps, tool_tmc, tool_sensor, tool_heater, tool_part_fan, tool_hotend_fan},
               {tool_version, core::Ticks(2'000'000)})
    {
        if (with_config) {
            const storage::BlobBytes blob = storage::writeBlob(validConfig(), 1);
            store.load(0, blob.data(), blob.size());
        }
        steps.watch(motion::stepLane(0));
        bed_sensor.count = 3079; // the bed at 25 degC
        tool_clock.advance(core::Ticks(TOOL_AHEAD));
        bus.a().setClock(clock);
        bus.b().setClock(tool_clock);
        steps.setClock(clock);
    }

    // One buffer of the ring: the interrupt fills it and wakes the motion task.
    void buffer()
    {
        steps.advance(1);
        if (serve) {
            motion.service();
        }
    }
    // One pass of both state tasks, with the ring draining as real time passes.
    void pass(bool poll_main = true)
    {
        clock.advance(core::Ticks(step));
        tool_clock.advance(core::Ticks(step));
        drained_ += step;
        while (drained_ >= hal::STEP_BUFFER_BYTES) {
            buffer();
            drained_ -= hal::STEP_BUFFER_BYTES;
        }
        if (serve) {
            motion.service();
        }
        if (poll_main) {
            main.poll();
        }
        tool_steps.runUntil(static_cast<uint32_t>(tool_clock.now().count())); // its interrupt
        if (tool_stalled) {
            return;
        }
        if (!tool_mute) {
            tool.poll();
            return;
        }
        // A toolhead that answers nothing. What reaches it is read, to count the stops sent to it.
        hal::CanFrame frame;
        while (bus.b().receive(frame)) {
            if (proto::classify(frame) == proto::MessageType::Estop) {
                ++stops_heard;
            }
            if (proto::classify(frame) == proto::MessageType::Fan) {
                fan_heard = proto::fanDuty(frame);
            }
        }
    }
    void run(uint32_t passes, bool poll_main = true)
    {
        for (uint32_t i = 0; i < passes; ++i) {
            pass(poll_main);
        }
    }
    // `homed` declares the three axes at zero, as an operator does before the first move.
    void boot(bool homed = true)
    {
        TEST_ASSERT_EQUAL(Status::Ok, main.init());
        TEST_ASSERT_EQUAL(Status::Ok, tool.init());
        run(23); // 25 passes in all: the timing tests count from there
        if (homed) {
            console.type("M998 X0 Y0 Z0");
            run(2); // and the motion task takes the request
        } else {
            run(2);
        }
    }

    // What a reset of the toolhead does to its RAM: a new object, a latch that is not tripped and a
    // watchdog that is not started. The other ports, which stand for the board, stay.
    void restartToolhead()
    {
        tool.~Toolhead();
        tool_dog.~FakeWatchdog();
        new (&tool_dog) host::FakeWatchdog(tool_clock);
        tool_latch.~EstopLatch();
        new (&tool_latch) core::EstopLatch();
        new (&tool) toolhead::Toolhead({tool_clock, bus.b(), extruder, tool_dog, tool_reset,
                                        tool_boot, tool_latch, tool_steps, tool_tmc, tool_sensor,
                                        tool_heater, tool_part_fan, tool_hotend_fan},
                                       {tool_version_, core::Ticks(2'000'000)});
        TEST_ASSERT_EQUAL(Status::Ok, tool.init());
    }

    uint32_t step = STEP; // ticks of a pass; the board's state task makes one a millisecond
    bool tool_mute = false;
    bool tool_stalled = false; // its state task does not run
    uint32_t stops_heard = 0;
    int fan_heard = -1; // the duty of the last FAN a mute toolhead got

    host::FakeTickSource clock;
    host::FakeTickSource tool_clock; // the toolhead counts from its own reset
    host::VirtualCanBus bus;
    host::FakeDriverEnable main_drivers;
    host::FakeTmc2209Bus tmc;
    host::FakeWatchdog main_dog;
    host::FakeBoardReset main_reset;
    host::FakeStepOutput steps;
    host::FakeEndStops endstops;
    host::FakeBlobStore store;
    host::FakeConsole console;
    host::FakeConsole web;
    core::EstopLatch main_latch;
    core::FlashInterlock interlock;
    storage::FlashGate flash{store, interlock};
    host::FakeBlobStore mesh_store;
    storage::FlashGate mesh_flash{mesh_store, interlock};
    motion::Motion::Store motion_store;
    motion::Motion motion{motion_store};
    host::FakeDriverEnable extruder;
    host::FakeWatchdog tool_dog;
    host::FakeBoardReset tool_reset;
    host::FakeBootloader tool_boot;
    core::EstopLatch tool_latch;
    host::FakeStepTimer tool_steps;
    host::FakeTmc2209Bus tool_tmc;
    host::FakeHeaterSensor tool_sensor;
    host::FakeHeater tool_heater;
    host::FakeHeaterSensor bed_sensor;
    host::FakeHeater bed_heater;
    host::FakeFan tool_part_fan;
    host::FakeFan tool_hotend_fan;
    host::FakeJobFile job_file;
    app::MainBoard main;
    toolhead::Toolhead tool;
    uint32_t tool_version_ = VERSION;
    size_t drained_ = 0;
    bool serve = true; // false: the motion task never runs
    app::ExtrusionStream stream;
    ERecorder extruded{stream};
};

// Runs until both boards read the map as locked, for at most two seconds.
void runUntilSynced(Rig& rig)
{
    const core::Tick until = rig.clock.now() + core::Ticks(4'000'000);
    while (!rig.main.toolheadSynced() && rig.clock.now() < until) {
        rig.run(1);
    }
    TEST_ASSERT_TRUE(rig.main.toolheadSynced());
    TEST_ASSERT_TRUE(rig.tool.synced());
}

// The toolhead seen as its bootloader takes it from the bus: the main board runs alone beside it.
void updatePasses(Rig& rig, test::FakeKatapult& boot, uint32_t passes)
{
    for (uint32_t i = 0; i < passes; ++i) {
        rig.clock.advance(core::Ticks(2'000)); // 1 ms
        rig.main.poll();
        boot.poll();
    }
}

void expectUpdated(Rig& rig, test::FakeKatapult& boot)
{
    TEST_ASSERT_TRUE(boot.completed);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(TOOL_IMAGE, boot.at(test::FakeKatapult::APPLICATION),
                                 TOOL_IMAGE_BYTES);
    TEST_ASSERT_TRUE(rig.console.wrote("update: write"));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(1, rig.main_reset.count());
}

void test_update_toolhead_leaves_a_version_mismatch()
{
    static Rig rig(VERSION ^ 1U);
    static test::FakeKatapult boot(rig.bus.b());
    rig.boot(false);
    TEST_ASSERT_EQUAL(TopState::Error, rig.main.state());
    rig.console.type("UPDATE_TOOLHEAD");
    updatePasses(rig, boot, 1'000);
    expectUpdated(rig, boot);
}

void test_update_toolhead_in_idle_sends_no_periodic_frame_and_takes_no_move()
{
    static Rig rig;
    static test::FakeKatapult boot(rig.bus.b());
    rig.boot();
    rig.console.type("UPDATE_TOOLHEAD");
    updatePasses(rig, boot, 1);
    const uint32_t before = boot.periodic;
    rig.console.type("G1 X1 F600");
    updatePasses(rig, boot, 1);
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.console.lastOutput());
    rig.console.type("UPDATE_TOOLHEAD");
    updatePasses(rig, boot, 1);
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.console.lastOutput());
    // Up to the reset, which on the host restarts nothing.
    for (uint32_t i = 0; i < 2'000 && rig.main_reset.count() == 0; ++i) {
        updatePasses(rig, boot, 1);
    }
    TEST_ASSERT_EQUAL(before, boot.periodic);
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead link lost"));
    TEST_ASSERT_TRUE(boot.completed);
    TEST_ASSERT_EQUAL(1, rig.main_reset.count());
}

// A main board that restarted during an update waits in INIT for a toolhead in its bootloader.
void test_update_toolhead_in_init_with_the_toolhead_in_its_bootloader()
{
    static Rig rig;
    static test::FakeKatapult boot(rig.bus.b());
    boot.in_bootloader = true;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    updatePasses(rig, boot, 10);
    TEST_ASSERT_EQUAL(TopState::Init, rig.main.state());
    rig.console.type("UPDATE_TOOLHEAD");
    updatePasses(rig, boot, 1'000);
    expectUpdated(rig, boot);
}

void test_update_toolhead_is_refused_with_a_move_a_latch_or_no_image()
{
    static Rig moving;
    moving.boot();
    moving.console.type("G1 X100 F600");
    moving.run(2);
    moving.console.type("UPDATE_TOOLHEAD");
    moving.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", moving.console.lastOutput());

    static Rig latched;
    latched.boot();
    latched.console.type("M112");
    latched.console.type("UPDATE_TOOLHEAD");
    latched.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", latched.console.lastOutput());

    static Rig bare(VERSION, true, 0);
    bare.boot();
    bare.console.type("UPDATE_TOOLHEAD");
    bare.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", bare.console.lastOutput());
}

void test_update_toolhead_stopped_by_m112_does_not_reset_the_main_board()
{
    static Rig rig;
    static test::FakeKatapult boot(rig.bus.b());
    rig.boot();
    rig.console.type("UPDATE_TOOLHEAD");
    for (uint32_t i = 0; i < 1'000 && boot.writes < 3; ++i) {
        updatePasses(rig, boot, 1);
    }
    rig.console.type("M112");
    updatePasses(rig, boot, 500);
    TEST_ASSERT_TRUE(rig.console.wrote("!! update: stopped"));
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(0, boot.pending());
    TEST_ASSERT_FALSE(boot.completed);
    TEST_ASSERT_EQUAL(0, rig.main_reset.count());
}

void test_update_toolhead_that_fails_says_why_and_can_be_typed_again()
{
    static Rig rig;
    static test::FakeKatapult boot(rig.bus.b());
    boot.present = false;
    rig.boot();
    rig.console.type("UPDATE_TOOLHEAD");
    updatePasses(rig, boot, 6'000);
    TEST_ASSERT_TRUE(rig.console.wrote("!! update: no bootloader"));
    // The toolhead may be in its bootloader: no move until it is updated or the board restarted.
    TEST_ASSERT_EQUAL(TopState::Error, rig.main.state());
    rig.console.type("G1 X1 F600");
    updatePasses(rig, boot, 1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    boot.present = true;
    rig.console.type("UPDATE_TOOLHEAD");
    updatePasses(rig, boot, 1'000);
    expectUpdated(rig, boot);
}

// An unpowered toolhead: the main board alone, and what it sends is read by nobody.
void silence(Rig& rig, uint32_t ms)
{
    hal::CanFrame frame;
    for (uint32_t i = 0; i < ms; ++i) {
        rig.clock.advance(core::Ticks(2'000)); // 1 ms
        rig.main.poll();
        while (rig.bus.b().receive(frame)) {
        }
    }
}

void test_a_silent_toolhead_is_lost_at_300_ms_and_found_again()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead link")); // the handshake says nothing
    silence(rig, 150);
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.main.link());
    TEST_ASSERT_TRUE(rig.main.toolheadKnown());
    silence(rig, 200);
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.main.link());
    TEST_ASSERT_FALSE(rig.main.toolheadKnown());
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead link lost"));
    TEST_ASSERT_TRUE(rig.web.wrote("toolhead link lost"));
    rig.run(150);
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.main.link());
    TEST_ASSERT_TRUE(rig.main.toolheadKnown());
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead link up"));
}

void test_a_late_main_board_reads_the_answer_before_the_limit()
{
    static Rig rig;
    rig.boot();
    rig.clock.advance(proto::SYNC_PERIOD);
    rig.main.poll(); // a hello out
    rig.tool.poll(); // and its answer waiting in the ring
    rig.clock.advance(core::Ticks(1'000'000));
    rig.main.poll();
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead link lost"));
}

void test_the_hello_of_another_build_does_not_keep_the_link()
{
    static Rig rig;
    rig.boot();
    for (uint32_t i = 0; i < 4; ++i) {
        silence(rig, 90);
        TEST_ASSERT_EQUAL(Status::Ok,
                          rig.bus.b().send(proto::makeHelloToolhead(VERSION ^ 1U, TopState::Idle)));
    }
    silence(rig, 1);
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.main.link());
}

void test_the_loss_is_not_said_after_an_estop()
{
    static Rig rig;
    rig.boot();
    rig.console.type("M112");
    silence(rig, 500);
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.main.link());
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead link lost"));
}

// A toolhead that says a state and nothing else: the frame of its latch, if it sent one, was not
// received.
void report(Rig& rig, TopState state)
{
    rig.tool_mute = true;
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.b().send(proto::makeHelloToolhead(VERSION, state)));
    rig.run(1);
}

void refused(Rig& rig, const char* line, const char* why)
{
    rig.console.type(line);
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING(why, rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_a_move_and_a_homing_are_refused_with_the_link_down()
{
    Rig rig;
    rig.boot();
    rig.tool_mute = true;
    rig.run(40);
    refused(rig, "G1 X10 F600", "!! toolhead link down");
    refused(rig, "G28 X", "!! toolhead link down");
    rig.tool_mute = false;
    rig.run(20);
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

// The limit is passed by the time the line is read: refused at rest, not taken and then stopped.
void test_a_move_read_in_the_pass_that_loses_the_link_is_refused()
{
    Rig rig;
    rig.boot();
    silence(rig, 150);
    rig.clock.advance(core::Ticks(400'000)); // 200 ms
    rig.console.type("G1 X10 F600");
    rig.main.poll();
    TEST_ASSERT_EQUAL_STRING("!! toolhead link down", rig.console.lastOutput());
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
}

void test_a_move_and_a_homing_are_refused_with_the_toolhead_stopped()
{
    Rig rig;
    rig.boot();
    report(rig, TopState::Estop);
    refused(rig, "G1 X10 F600", "!! toolhead in estop");
    refused(rig, "G28 X", "!! toolhead in estop");
    report(rig, TopState::Error);
    refused(rig, "G1 X10 F600", "!! toolhead in error");
    refused(rig, "G28 X", "!! toolhead in error");
}

void test_the_ways_out_are_not_refused_with_an_unavailable_toolhead()
{
    Rig rig;
    rig.boot();
    report(rig, TopState::Estop);
    for (const char* line : {"M999", "M998 X0 Y0 Z0"}) {
        rig.console.type(line);
        rig.run(1);
        TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    }
    rig.console.type("UPDATE_TOOLHEAD");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("update: enter"));
}

// The move is under way and has put steps out.
void startLongMove(Rig& rig)
{
    rig.console.type("G1 X200 F600");
    rig.run(30);
    TEST_ASSERT_TRUE(rig.steps.running());
}

// The toolhead falls silent: nothing at 150 ms, stopped by 350 ms, and the frame is sent.
void expectStopOnLoss(Rig& rig)
{
    rig.tool_mute = true;
    rig.run(15);
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
    rig.run(20);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(EstopReason::LinkLost, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_UINT32(1, rig.stops_heard);
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead link lost"));
}

void test_a_lost_link_stops_a_move()
{
    Rig rig;
    rig.boot();
    startLongMove(rig);
    expectStopOnLoss(rig);
}

// The CAN wires open and put back (link §5).
void test_wires_cut_at_rest_drop_the_link_and_it_returns_alone()
{
    Rig rig;
    rig.boot();
    rig.bus.cut();
    rig.run(100);
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead link lost"));
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.tool.link());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    refused(rig, "G1 X10 F600", "!! toolhead link down");
    rig.bus.restore();
    rig.run(50);
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead link up"));
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.tool.link());
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_wires_cut_during_a_move_stop_both_boards_once_back()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X100 F600");
    rig.run(5);
    rig.bus.cut();
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(EstopReason::LinkLost, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    rig.bus.restore();
    rig.run(20);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    rig.run(50); // past the link limit: in ESTOP the main board sends no hello
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.main.link());
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.tool.link());
    // The latch of the main board is left only by its restart, after which M999 clears the
    // toolhead.
    rig.console.type("M999");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
}

// The ring of the toolhead filled past its depth before its loop reads it: `over` frames refused.
void overrun(Rig& rig, uint32_t over)
{
    for (uint32_t i = 0; i < host::CanQueue::DEPTH + over; ++i) {
        (void)rig.bus.a().send(proto::makeSync(rig.clock.now()));
    }
}

void test_the_frames_the_toolhead_drops_are_said_at_most_once_a_second()
{
    Rig rig;
    rig.boot();
    rig.run(10);
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead can rx dropped 0"));
    overrun(rig, 4);
    rig.run(2);
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead can rx dropped 4"));
    overrun(rig, 1);
    rig.run(1);
    overrun(rig, 1);
    rig.run(50);
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead can rx dropped 5"));
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead can rx dropped 6"));
    rig.run(60);
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead can rx dropped 6"));
    const size_t said = rig.console.outputCount();
    rig.run(150); // an unchanged count is not said again
    TEST_ASSERT_EQUAL(said, rig.console.outputCount());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_a_report_the_controller_refuses_is_sent_later()
{
    Rig rig;
    rig.boot();
    overrun(rig, 2);
    rig.bus.b().setSlowRecovery(true);
    rig.bus.b().forceState(hal::CanBusState::BusOff);
    rig.run(5);
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead can rx dropped 2"));
    rig.bus.b().forceState(hal::CanBusState::Active);
    rig.run(2);
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead can rx dropped 2"));
}

// A queue full of hellos refuses the ESTOP, which is offered again until there is room.
void test_a_stop_with_a_full_queue_reaches_the_toolhead_once_the_wires_are_back()
{
    Rig rig;
    rig.boot();
    rig.bus.cut();
    rig.run(200);
    rig.main.estop(EstopReason::Console);
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    rig.bus.restore();
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
}

void test_a_lost_link_stops_a_paused_move()
{
    Rig rig;
    rig.boot();
    startLongMove(rig);
    rig.console.type("M25");
    rig.run(20);
    expectStopOnLoss(rig);
}

void test_a_lost_link_stops_a_homing()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 200 * 80); // 200 mm at 80 steps/mm
    rig.console.type("G28 X");
    rig.run(10);
    TEST_ASSERT_EQUAL(core::Activity::Homing, rig.main.facets().activity);
    expectStopOnLoss(rig);
}

void expectStopOnReport(TopState state, const char* why)
{
    Rig rig;
    rig.boot();
    startLongMove(rig);
    report(rig, state);
    rig.run(2);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(EstopReason::Remote, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_UINT32(0, rig.stops_heard);
    TEST_ASSERT_TRUE(rig.console.wrote(why));
    TEST_ASSERT_TRUE(rig.web.wrote(why));
}

void test_a_toolhead_that_reports_a_stop_stops_a_move_with_no_frame_back()
{
    expectStopOnReport(TopState::Estop, "toolhead in estop");
    expectStopOnReport(TopState::Error, "toolhead in error");
}

// Lines enough to fill the request ring, with the motion task not run.
void fillQueue(Rig& rig)
{
    const char* lines[2] = {"G1 X1 F600", "G1 X0 F600"};
    for (uint32_t i = 0; i < motion::Motion::REQUESTS; ++i) {
        rig.console.type(lines[i % 2]);
        rig.main.poll();
        TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    }
}

// What the bench analyser (`vertex-bench compare`) counts on the pins: the rising edges of each
// STEP lane, by the direction of the axis at that edge. DIR on the pin is the machine direction XOR
// the polarity of the axis, so the count is in the machine direction, as the reference file is.
class StepCounter final : public host::PinObserver
{
  public:
    explicit StepCounter(const core::MachineConfig& config)
    {
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            invert_[a] = config.axes[a].invert_direction;
        }
    }
    void onPins(uint8_t byte) override
    {
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            const bool step = (byte & motion::stepLane(a)) != 0;
            if (step && !high_[a]) {
                const bool level = (byte & motion::dirLane(a)) != 0;
                ++count_[a][level != invert_[a] ? 0 : 1];
            }
            high_[a] = step;
        }
    }
    uint32_t forward(uint8_t axis) const { return count_[axis][0]; }
    uint32_t reverse(uint8_t axis) const { return count_[axis][1]; }

  private:
    bool invert_[core::AXIS_COUNT] = {};
    bool high_[core::AXIS_COUNT] = {};
    uint32_t count_[core::AXIS_COUNT][2] = {};
};

// The steps of a G-code file in the format of `vertex-bench compare --reference`; E is not in the
// main board's stream, so it is zero.
size_t referenceText(const StepCounter& counter, char* out, size_t capacity)
{
    const int n = std::snprintf(
        out, capacity,
        "{\"axes\": {\"X\": {\"fwd\": %u, \"rev\": %u}, \"Y\": {\"fwd\": %u, \"rev\": %u}, "
        "\"Z\": {\"fwd\": %u, \"rev\": %u}, \"E\": {\"fwd\": 0, \"rev\": 0}}}\n",
        counter.forward(0), counter.reverse(0), counter.forward(1), counter.reverse(1),
        counter.forward(2), counter.reverse(2));
    TEST_ASSERT_TRUE(n > 0 && static_cast<size_t>(n) < capacity);
    return static_cast<size_t>(n);
}

// Sends the file as tools/send_gcode.py does: one line, then the wait for its answer. The machine
// of the bench: 80 steps/mm on X and Y, 400 on Z (1/16 microstep), X inverted.
void runFile(const char* path, Rig& rig, StepCounter& counter)
{
    std::FILE* file = std::fopen(path, "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(file, path);
    rig.steps.observe(&counter);
    char line[96];
    while (std::fgets(line, sizeof line, file) != nullptr) {
        // A line longer than the buffer comes in pieces: the rest of a comment is dropped, and a
        // command that long is what the sender refuses.
        const bool whole = std::strchr(line, '\n') != nullptr || std::feof(file) != 0;
        line[std::strcspn(line, ";\r\n")] = '\0'; // as the sender: no comment, no blank line
        if (!whole) {
            TEST_ASSERT_EQUAL_MESSAGE('\0', line[0], "a command line is over 95 characters");
            for (int c = std::fgetc(file); c != '\n' && c != EOF; c = std::fgetc(file)) {
            }
        }
        if (line[0] == '\0') {
            continue;
        }
        const size_t before = rig.console.answers();
        rig.console.type(line);
        // An ignored line is reported with a `//` line before its `ok`.
        for (uint32_t i = 0; i < 20'000 && (rig.console.answers() == before ||
                                            std::strncmp(rig.console.lastOutput(), "//", 2) == 0);
             ++i) {
            rig.run(1);
        }
        TEST_ASSERT_TRUE_MESSAGE(rig.console.answers() > before, "a line was never answered");
        TEST_ASSERT_EQUAL_STRING_MESSAGE("ok", rig.console.lastOutput(), line);
    }
    std::fclose(file);
    for (uint32_t i = 0;
         i < 20'000 && (rig.main.facets().activity != core::Activity::None || rig.steps.running());
         ++i) {
        rig.run(1);
    }
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
}

// The reference is the committed file; VERTEX_WRITE_REFERENCE=1 rewrites it from the run.
void checkReference(const char* name, const StepCounter& counter)
{
    char path[96];
    std::snprintf(path, sizeof path, "test/data/%s.steps.json", name);
    char text[256];
    const size_t size = referenceText(counter, text, sizeof text);
    if (std::getenv("VERTEX_WRITE_REFERENCE") != nullptr) {
        std::FILE* out = std::fopen(path, "wb");
        TEST_ASSERT_NOT_NULL_MESSAGE(out, path);
        std::fwrite(text, 1, size, out);
        std::fclose(out);
        return;
    }
    std::FILE* in = std::fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(in, path);
    char saved[256] = {};
    const size_t got = std::fread(saved, 1, sizeof saved - 1, in);
    std::fclose(in);
    TEST_ASSERT_EQUAL_size_t(size, got);
    TEST_ASSERT_EQUAL_STRING(text, saved);
}

core::MachineConfig benchConfig()
{
    // The axes of tools/config_bench.json: steps, polarity, travel, speed and acceleration.
    core::MachineConfig c = validConfig();
    c.axes[0].invert_direction = true;
    c.axes[2].steps_per_mm = 400.0F;
    const float speed[3] = {400.0F, 250.0F, 50.0F};
    const float accel[3] = {8000.0F, 4000.0F, 500.0F};
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        c.axes[a].max_mm = 200.0F;
        c.axes[a].max_speed_mm_s = speed[a];
        c.axes[a].max_accel_mm_s2 = accel[a];
    }
    return c;
}

void test_a_short_segment_file_puts_out_exactly_its_steps()
{
    const core::MachineConfig config = benchConfig();
    Rig rig(VERSION, false);
    const storage::BlobBytes blob = storage::writeBlob(config, 1);
    rig.store.load(0, blob.data(), blob.size());
    rig.boot();
    StepCounter counter(config);
    runFile("test/data/short_segments.gcode", rig, counter);
    // Up 800 steps on X and Y, then 400 back on Y: the end is X 10 mm, Y 5 mm.
    TEST_ASSERT_EQUAL_UINT32(800, counter.forward(0));
    TEST_ASSERT_EQUAL_UINT32(0, counter.reverse(0));
    TEST_ASSERT_EQUAL_UINT32(800, counter.forward(1));
    TEST_ASSERT_EQUAL_UINT32(400, counter.reverse(1));
    TEST_ASSERT_EQUAL_UINT32(0, counter.forward(2) + counter.reverse(2));
    TEST_ASSERT_EQUAL_FLOAT(10.0F, rig.main.position(0));
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.position(1));
    checkReference("short_segments", counter);
}

void test_a_circle_file_returns_to_where_it_started_and_puts_out_its_steps()
{
    const core::MachineConfig config = benchConfig();
    Rig rig(VERSION, false);
    const storage::BlobBytes blob = storage::writeBlob(config, 1);
    rig.store.load(0, blob.data(), blob.size());
    rig.boot();
    StepCounter counter(config);
    runFile("test/data/circle.gcode", rig, counter);
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        TEST_ASSERT_EQUAL_UINT32(counter.forward(a),
                                 counter.reverse(a)); // net zero: back at the origin
        TEST_ASSERT_TRUE(counter.forward(a) > 0);
        TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.position(a));
    }
    TEST_ASSERT_EQUAL_UINT32(80, counter.forward(2)); // 0.2 mm of Z at 400 steps/mm
    checkReference("circle", counter);
}

// The filament a file asks for, in mm, signed: its own reading of M82, M83, G90, G91 and G92.
float fileE(const char* path)
{
    std::FILE* file = std::fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(file, path);
    char line[256];
    bool relative = false;
    bool e_relative = false;
    float e = 0.0F;
    float flow = 1.0F;
    double total = 0.0;
    while (std::fgets(line, sizeof line, file) != nullptr) {
        line[std::strcspn(line, ";\r\n")] = '\0';
        const bool move = std::strncmp(line, "G0 ", 3) == 0 || std::strncmp(line, "G1 ", 3) == 0;
        if (std::strncmp(line, "M82", 3) == 0 || std::strncmp(line, "M83", 3) == 0) {
            e_relative = line[2] == '3';
        } else if (std::strncmp(line, "G90", 3) == 0 || std::strncmp(line, "G91", 3) == 0) {
            relative = line[2] == '1';
        } else if (std::strncmp(line, "M221 S", 6) == 0) {
            flow = std::strtof(line + 6, nullptr) / 100.0F;
        }
        const char* word = std::strstr(line, " E");
        if (word == nullptr) {
            continue;
        }
        const float value = std::strtof(word + 2, nullptr);
        if (std::strncmp(line, "G92", 3) == 0) {
            e = value;
        } else if (move) {
            const float delta = relative || e_relative ? value : value - e;
            e += delta;
            total += static_cast<double>(delta * flow);
        }
    }
    std::fclose(file);
    return static_cast<float>(total);
}

void test_an_extrusion_file_puts_out_the_filament_it_asks_for()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    StepCounter counter(validConfig());
    runFile("test/data/extrusion.gcode", rig, counter);
    TEST_ASSERT_EQUAL_FLOAT(5.0F, fileE("test/data/extrusion.gcode"));
    TEST_ASSERT_INT32_WITHIN(1, 2000, rig.extruded.steps); // 400 steps/mm
}

// A sliced file, which is not in the repository: VERTEX_SLICED_FILE names it and
// VERTEX_SLICED_REFERENCE, if set, is where the counts are written for `vertex-bench compare`. The
// file has no G28: the homing of a run on the bench is not in the count, it is made before.
void test_a_sliced_file_runs_to_its_end_and_puts_out_its_steps()
{
    const char* const path = std::getenv("VERTEX_SLICED_FILE");
    if (path == nullptr) {
        TEST_IGNORE_MESSAGE("set VERTEX_SLICED_FILE to run it");
    }
    const core::MachineConfig config = benchConfig();
    Rig rig(VERSION, false);
    const storage::BlobBytes blob = storage::writeBlob(config, 1);
    rig.store.load(0, blob.data(), blob.size());
    rig.boot();
    runUntilSynced(rig);
    StepCounter counter(config);
    runFile(path, rig, counter);
    char text[256];
    const size_t size = referenceText(counter, text, sizeof text);
    std::printf("steps %s", text);
    TEST_ASSERT_INT32_WITHIN(1, std::lround(fileE(path) * config.extruder_steps_per_mm),
                             rig.extruded.steps);
    std::printf("position um %ld %ld %ld\n", std::lround(rig.main.position(0) * 1000.0F),
                std::lround(rig.main.position(1) * 1000.0F),
                std::lround(rig.main.position(2) * 1000.0F));
    const char* const out = std::getenv("VERTEX_SLICED_REFERENCE");
    if (out != nullptr) {
        std::FILE* file = std::fopen(out, "wb");
        TEST_ASSERT_NOT_NULL_MESSAGE(file, out);
        std::fwrite(text, 1, size, file);
        std::fclose(file);
    }
}

// Types a line, gives it time until it is answered "ok", as a sender does.
void typeAndWait(Rig& rig, const char* line)
{
    const size_t before = rig.console.answers();
    rig.console.type(line);
    for (uint32_t i = 0; i < 20'000 && rig.console.answers() == before; ++i) {
        rig.run(1);
    }
    TEST_ASSERT_EQUAL_STRING_MESSAGE("ok", rig.console.lastOutput(), line);
}

void finishMoves(Rig& rig)
{
    for (uint32_t i = 0;
         i < 20'000 && (rig.main.facets().activity != core::Activity::None || rig.steps.running());
         ++i) {
        rig.run(1);
    }
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_a_retraction_before_homing_moves_only_e()
{
    Rig rig;
    rig.boot(false);
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E-2 F1800");
    rig.run(1);
    TEST_ASSERT_EQUAL(core::Activity::Moving, rig.main.facets().activity);
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT32(-800, rig.extruded.steps);
    TEST_ASSERT_EQUAL_UINT32(0, rig.steps.edges());
}

void test_a_held_line_extrudes_once()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    char line[32];
    for (uint32_t i = 0; i <= motion::Motion::REQUESTS; ++i) {
        const size_t before = rig.console.answers();
        std::snprintf(line, sizeof line, "G1 X%u E%u.5 F600", static_cast<unsigned>(i % 2),
                      static_cast<unsigned>(i));
        rig.console.type(line);
        rig.main.poll();
        if (i == motion::Motion::REQUESTS) {
            TEST_ASSERT_EQUAL_MESSAGE(before, rig.console.answers(), "the last line is held");
        }
    }
    for (uint32_t i = 0; i < 20'000 && rig.console.answers() <= motion::Motion::REQUESTS; ++i) {
        rig.run(1);
    }
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT32(32 * 400 + 200, rig.extruded.steps);
}

void test_a_refused_line_leaves_e_where_it_was()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X500 E5 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    typeAndWait(rig, "G1 E1 F600");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT32(400, rig.extruded.steps);
}

void test_g92_e0_and_the_modes_keep_the_total_exact()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    for (const char* line : {"M82", "G1 E1 F600", "G92 E0", "G1 E1", "M83", "G1 E1"}) {
        typeAndWait(rig, line);
    }
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT32(1200, rig.extruded.steps);
}

// M221 scales what the motor feeds: the E of the file stays, and an absolute E does not drift.
void test_the_flow_factor_scales_the_extrusion()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    for (const char* line : {"M221 S50", "G1 E2 F600", "G1 E4", "M221 S100", "G1 E6"}) {
        typeAndWait(rig, line);
    }
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT32(1600, rig.extruded.steps); // 1 + 1 + 2 mm at 400 steps/mm
}

void test_an_e_move_longer_than_a_line_is_refused()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E2000 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(core::Activity::None, rig.main.facets().activity);
    TEST_ASSERT_EQUAL_INT32(0, rig.extruded.steps);
}

// As a sliced file: absolute E, short segments, each a fraction of a step off.
void test_many_absolute_extrusions_add_up_to_the_last_e()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "M82");
    char line[48];
    for (uint32_t i = 1; i <= 200; ++i) {
        std::snprintf(line, sizeof line, "G1 X%u.%u E%.5f F3000", static_cast<unsigned>(i / 10),
                      static_cast<unsigned>(i % 10),
                      static_cast<double>(0.03341F * static_cast<float>(i)));
        typeAndWait(rig, line);
    }
    finishMoves(rig);
    TEST_ASSERT_INT32_WITHIN(1, 2673, rig.extruded.steps); // 6.682 mm at 400 steps/mm
}

// The planner is left at the target of a homing that failed: a move of E alone holds the axes.
void test_a_retraction_after_a_failed_homing_moves_no_axis()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 80'000); // 1000 mm, past the travel: the approach runs out
    rig.console.type("G28 X");
    rig.run(2); // the homing begins
    finishMoves(rig);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_TRUE(rig.steps.edges() > 0); // the approach ran out
    const uint32_t edges = rig.steps.edges();
    typeAndWait(rig, "G1 E-2 F1800");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_UINT32(edges, rig.steps.edges());
    TEST_ASSERT_EQUAL_INT32(-800, rig.extruded.steps);
}

namespace
{

// A mesh of four points over the bed of validConfig(), low on one side and high on the other.
motion::BedMesh slope(float left_mm, float right_mm)
{
    motion::BedMesh m;
    m.max_mm[0] = 200.0F;
    m.max_mm[1] = 200.0F;
    m.points[0] = 2;
    m.points[1] = 2;
    for (auto& row : m.offset_mm) {
        row[0] = left_mm;
        row[1] = right_mm;
    }
    return m;
}

} // namespace

// The limit is of the Z asked for: the motor goes under zero where the bed is low (#332).
void test_a_mesh_takes_the_motor_under_zero_and_the_travel_still_holds()
{
    Rig rig;
    const motion::BedMesh mesh = slope(-0.5F, -0.5F);
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.motion.setMesh(&mesh));
    typeAndWait(rig, "G1 X20 Y20 Z0 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(-40, rig.endstops.at(2));
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.position(2));
    for (const char* line : {"G1 Z-0.1", "G1 Z220.1", "G1 X-0.1"}) {
        rig.console.type(line);
        rig.run(2);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! travel", rig.console.lastOutput(), line);
    }
    TEST_ASSERT_EQUAL_INT64(-40, rig.endstops.at(2));
}

// With the head low over a corrected bed, a homing of X must not move Z, nor lose where it is.
void test_a_homing_of_x_keeps_z_with_a_mesh()
{
    Rig rig;
    const motion::BedMesh mesh = slope(0.0F, 0.5F);
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.motion.setMesh(&mesh));
    typeAndWait(rig, "G1 X200 Z0 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(40, rig.endstops.at(2));
    typeAndWait(rig, "G28 X");
    rig.run(2);
    finishMoves(rig);
    TEST_ASSERT_EQUAL_UINT8(7, rig.main.facets().homed_mask);
    TEST_ASSERT_EQUAL_INT64(40, rig.endstops.at(2));
    typeAndWait(rig, "G1 X100 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(20, rig.endstops.at(2));
}

// Declared where M114 says it is, the head stays there at the next line.
void test_a_declared_z_is_the_one_asked_for_with_a_mesh()
{
    Rig rig;
    const motion::BedMesh mesh = slope(-0.5F, -0.5F);
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.motion.setMesh(&mesh));
    typeAndWait(rig, "G1 X20 Z0 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(-40, rig.endstops.at(2));
    typeAndWait(rig, "M998 Z0");
    typeAndWait(rig, "G1 X30 Z0 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(-40, rig.endstops.at(2));
}

void test_a_pause_with_a_mesh_ends_on_the_surface_and_takes_no_other_mesh()
{
    Rig rig;
    const motion::BedMesh mesh = slope(-0.5F, 0.5F);
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.motion.setMesh(&mesh));
    typeAndWait(rig, "G1 X200 Z0 F6000");
    rig.run(50);
    TEST_ASSERT_EQUAL(Status::Rejected, rig.motion.setMesh(nullptr));
    rig.console.type("M25");
    rig.run(50);
    TEST_ASSERT_TRUE(rig.motion.pauseState() == motion::PauseState::Held);
    TEST_ASSERT_EQUAL(Status::Rejected, rig.motion.setMesh(nullptr));
    rig.console.type("M24");
    rig.run(2);
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(40, rig.endstops.at(2));
}

// The offset of Z (#335): the motor moves at once at rest, and the Z told stays.
void test_a_z_offset_moves_the_motor_at_rest_and_not_the_z_told()
{
    Rig rig;
    rig.boot();
    typeAndWait(rig, "G1 X20 Z1 F6000");
    finishMoves(rig);
    typeAndWait(rig, "SET_GCODE_OFFSET Z_ADJUST=+0.05 MOVE=1");
    finishMoves(rig);
    typeAndWait(rig, "SET_GCODE_OFFSET Z_ADJUST=-0.15 MOVE=1");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(80 - 8, rig.endstops.at(2));
    TEST_ASSERT_EQUAL_FLOAT(1.0F, rig.main.position(2));
    TEST_ASSERT_FLOAT_WITHIN(1.0e-4F, -0.1F, rig.main.meshInfo().z_adjust_mm);
    // The same again: a move of no steps ends too.
    typeAndWait(rig, "SET_GCODE_OFFSET Z=-0.1 MOVE=1");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(72, rig.endstops.at(2));
    // Without MOVE the next line takes it, at any height.
    typeAndWait(rig, "SET_GCODE_OFFSET Z=0.2");
    rig.run(20);
    TEST_ASSERT_EQUAL_INT64(72, rig.endstops.at(2));
    typeAndWait(rig, "G1 X40 Z20 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(1600 + 16, rig.endstops.at(2));
    typeAndWait(rig, "SET_GCODE_OFFSET Z=0 MOVE=1");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(1600, rig.endstops.at(2));
}

void test_a_z_offset_is_refused_past_its_limit_and_not_homed()
{
    Rig rig;
    rig.boot(false);
    rig.console.type("SET_GCODE_OFFSET Z=0.1 MOVE=1");
    rig.run(20);
    TEST_ASSERT_EQUAL_STRING("!! not homed", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.meshInfo().z_adjust_mm);
    typeAndWait(rig, "M998 X0 Y0 Z0");
    typeAndWait(rig, "SET_GCODE_OFFSET Z=-1");
    for (const char* line : {"SET_GCODE_OFFSET Z_ADJUST=-0.05 MOVE=1", "SET_GCODE_OFFSET Z=1.1"}) {
        rig.console.type(line);
        rig.run(20);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! travel", rig.console.lastOutput(), line);
    }
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, rig.main.meshInfo().z_adjust_mm);
}

// With an axis not homed the moves are of the motor, and would take the offset off.
void test_a_z_offset_does_not_move_with_only_z_homed()
{
    Rig rig;
    rig.boot(false);
    typeAndWait(rig, "M998 Z0");
    rig.console.type("SET_GCODE_OFFSET Z=0.1 MOVE=1");
    rig.run(20);
    TEST_ASSERT_EQUAL_STRING("!! not homed", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.meshInfo().z_adjust_mm);
}

// It passes the lines that wait in front of the planner: those would hold it back for minutes.
void test_a_z_offset_of_an_operator_passes_the_queued_lines_of_a_job()
{
    Rig rig;
    rig.boot();
    // 40 lines of 200 mm: 6 fill the planner, 32 wait behind them.
    std::string file = "G1 Z1 F6000\n";
    for (int i = 0; i < 20; ++i) {
        file += "G1 X200\nG1 X0\n";
    }
    rig.job_file.content = file;
    typeAndWait(rig, "SDCARD_PRINT_FILE FILENAME=a.gcode");
    rig.run(20);
    TEST_ASSERT_TRUE(rig.motion.full());
    typeAndWait(rig, "SET_GCODE_OFFSET Z_ADJUST=0.1 MOVE=1");
    int legs = 0;
    int64_t last = rig.endstops.at(0);
    bool rising = true;
    for (uint32_t i = 0; i < 40'000 && rig.endstops.at(2) < 88; ++i) {
        rig.run(1);
        const int64_t x = rig.endstops.at(0);
        if (x != last && (x > last) != rising) {
            rising = x > last;
            ++legs;
        }
        last = x;
    }
    TEST_ASSERT_EQUAL_INT64(88, rig.endstops.at(2));
    TEST_ASSERT_LESS_THAN(9, legs);
    for (uint32_t i = 0; i < 40'000 && rig.main.facets().job != core::JobState::None; ++i) {
        rig.run(1);
    }
    TEST_ASSERT_TRUE(rig.main.jobResult() == core::JobResult::Complete);
    TEST_ASSERT_EQUAL_INT64(88, rig.endstops.at(2));
}

// In a file it is of the lines after it.
void test_a_z_offset_of_a_file_keeps_its_place()
{
    Rig rig;
    rig.boot();
    rig.job_file.content = "G1 X100 Z1 F6000\nSET_GCODE_OFFSET Z=0.2 MOVE=1\nG1 X0\n";
    typeAndWait(rig, "SDCARD_PRINT_FILE FILENAME=a.gcode");
    int64_t highest = 0;
    for (uint32_t i = 0; i < 20'000 && rig.endstops.at(0) < 8000; ++i) {
        rig.run(1);
        highest = std::max(highest, rig.endstops.at(2));
    }
    TEST_ASSERT_EQUAL_INT64(80, highest);
    for (uint32_t i = 0; i < 20'000 && rig.main.facets().job != core::JobState::None; ++i) {
        rig.run(1);
    }
    TEST_ASSERT_TRUE(rig.main.jobResult() == core::JobResult::Complete);
    TEST_ASSERT_EQUAL_INT64(96, rig.endstops.at(2));
}

void test_a_cancelled_job_keeps_the_z_asked_for_with_a_mesh()
{
    Rig rig;
    const motion::BedMesh mesh = slope(-0.5F, 0.5F);
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.motion.setMesh(&mesh));
    rig.job_file.content = "G1 X200 Z1 F6000\n";
    rig.console.type("SDCARD_PRINT_FILE FILENAME=a.gcode");
    rig.run(100);
    TEST_ASSERT_EQUAL(core::Activity::Moving, rig.main.facets().activity);
    rig.console.type("CANCEL_PRINT");
    rig.run(2);
    finishMoves(rig);
    const float x = rig.main.position(0);
    TEST_ASSERT_TRUE(x > 1.0F && x < 199.0F);
    TEST_ASSERT_FLOAT_WITHIN(1.0F / 80.0F, x / 200.0F, rig.main.position(2));
    typeAndWait(rig, "G1 X100 Z1 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(80, rig.endstops.at(2));
}

namespace
{

// Runs until the move of the probing has ended and its lines are out.
void settle(Rig& rig)
{
    rig.run(2);
    for (uint32_t i = 0; i < 20'000 && !rig.motion.idle(); ++i) {
        rig.run(1);
    }
    rig.run(2);
}

void probeLine(Rig& rig, const char* line)
{
    rig.console.type(line);
    settle(rig);
}

void startProbing(Rig& rig, const char* line = "BED_MESH_CALIBRATE PROBE_COUNT=2")
{
    rig.boot();
    probeLine(rig, line);
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    TEST_ASSERT_EQUAL(core::Activity::Probing, rig.main.facets().activity);
}

// From Z 5 to near the bed: 1 mm, and then steps of 0.2.
void lowerTo(Rig& rig, int fifths)
{
    for (int i = 0; i < 4; ++i) {
        probeLine(rig, "TESTZ Z=-1");
    }
    for (int i = 5; i > fifths; --i) {
        probeLine(rig, "TESTZ Z=-0.2");
    }
}

} // namespace

// Four points in a snake, each at a height of its own, and the new mesh is in use (#333).
void test_a_mesh_probed_by_hand_is_in_use_after_its_last_point()
{
    Rig rig;
    startProbing(rig);
    TEST_ASSERT_TRUE(rig.console.wrote("// bed mesh: point 1 of 4"));
    TEST_ASSERT_EQUAL_STRING("// Z position: ?????? --> 5.000 <-- ??????",
                             rig.console.lastOutput());
    const int32_t x[] = {20, 200, 200, 20};
    const int32_t y[] = {20, 20, 200, 200};
    const int fifths[] = {-1, 1, 2, 0};
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_EQUAL_INT64(x[i] * 80, rig.endstops.at(0));
        TEST_ASSERT_EQUAL_INT64(y[i] * 80, rig.endstops.at(1));
        TEST_ASSERT_EQUAL_INT64(400, rig.endstops.at(2));
        lowerTo(rig, fifths[i]);
        TEST_ASSERT_EQUAL_INT64(fifths[i] * 16, rig.endstops.at(2));
        TEST_ASSERT_EQUAL(core::Activity::Probing, rig.main.facets().activity);
        probeLine(rig, "ACCEPT");
    }
    TEST_ASSERT_EQUAL_STRING("// bed mesh: done", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.main.probeInfo().active);
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.position(2));
    TEST_ASSERT_EQUAL(Status::Ok, rig.interlock.claimFlash());
    rig.interlock.releaseFlash();
    for (int i = 0; i < 4; ++i) {
        char line[48];
        std::snprintf(line, sizeof line, "G1 X%ld Y%ld Z0 F6000", static_cast<long>(x[i]),
                      static_cast<long>(y[i]));
        typeAndWait(rig, line);
        finishMoves(rig);
        TEST_ASSERT_EQUAL_INT64(fifths[i] * 16, rig.endstops.at(2));
    }
}

namespace
{

// A mesh of four points, -0.2 mm at the left and 0.2 mm at the right, in use and not saved.
void probeMesh(Rig& rig)
{
    startProbing(rig);
    for (const int fifths : {-1, 1, 1, -1}) {
        lowerTo(rig, fifths);
        probeLine(rig, "ACCEPT");
    }
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

// The board after a reset: another one with the same flash.
void bootWithFlashOf(Rig& after, Rig& before)
{
    for (uint8_t copy = 0; copy < hal::BLOB_COPY_COUNT; ++copy) {
        app::MeshBytes bytes{};
        TEST_ASSERT_EQUAL(Status::Ok, before.mesh_store.read(copy, bytes.data(), bytes.size()));
        after.mesh_store.load(copy, bytes.data(), bytes.size());
    }
    after.boot();
}

int64_t motorAtZero(Rig& rig, const char* x)
{
    char line[32];
    std::snprintf(line, sizeof line, "G1 X%s Y20 Z0 F6000", x);
    typeAndWait(rig, line);
    finishMoves(rig);
    return rig.endstops.at(2);
}

} // namespace

void test_a_mesh_is_not_saved_in_a_move_and_a_failed_write_keeps_the_stored_one()
{
    static Rig rig;
    probeMesh(rig);
    typeAndWait(rig, "SAVE_CONFIG");
    typeAndWait(rig, "BED_MESH_PROFILE REMOVE=\"default\"");
    typeAndWait(rig, "G1 X100 F600");
    rig.console.type("SAVE_CONFIG");
    rig.run(3);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    finishMoves(rig);
    rig.mesh_store.failWrites(true);
    rig.console.type("SAVE_CONFIG");
    rig.run(3);
    TEST_ASSERT_EQUAL_STRING("!! save failed", rig.console.lastOutput());
    TEST_ASSERT_TRUE(rig.main.meshInfo().unsaved);
    static Rig after;
    bootWithFlashOf(after, rig);
    TEST_ASSERT_TRUE(after.main.meshInfo().active);
}

void test_a_mesh_is_cleared_loaded_and_removed()
{
    static Rig rig;
    rig.boot();
    for (const char* line : {"BED_MESH_PROFILE LOAD=default", "BED_MESH_PROFILE REMOVE=default"}) {
        rig.console.type(line);
        rig.run(2);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! no bed mesh", rig.console.lastOutput(), line);
    }
    typeAndWait(rig, "BED_MESH_CLEAR"); // with none, as the start of a print does
    static Rig meshed;
    probeMesh(meshed);
    typeAndWait(meshed, "SAVE_CONFIG");
    TEST_ASSERT_EQUAL_INT64(-16, motorAtZero(meshed, "20"));
    // Typed in a move: it waits for its end.
    typeAndWait(meshed, "G1 X30 F600");
    typeAndWait(meshed, "BED_MESH_CLEAR");
    TEST_ASSERT_FALSE(meshed.main.meshInfo().active);
    TEST_ASSERT_NOT_NULL(meshed.main.meshInfo().mesh);
    TEST_ASSERT_FALSE(meshed.main.meshInfo().unsaved);
    TEST_ASSERT_EQUAL_INT64(0, motorAtZero(meshed, "20"));
    typeAndWait(meshed, "BED_MESH_PROFILE LOAD=\"default\"");
    TEST_ASSERT_EQUAL_INT64(-16, motorAtZero(meshed, "20"));
    typeAndWait(meshed, "BED_MESH_PROFILE REMOVE=\"default\"");
    TEST_ASSERT_NULL(meshed.main.meshInfo().mesh);
    TEST_ASSERT_TRUE(meshed.main.meshInfo().unsaved);
    TEST_ASSERT_EQUAL_INT64(0, motorAtZero(meshed, "20"));
    typeAndWait(meshed, "SAVE_CONFIG");
    TEST_ASSERT_FALSE(meshed.main.meshInfo().unsaved);
    static Rig after;
    bootWithFlashOf(after, meshed);
    TEST_ASSERT_NULL(after.main.meshInfo().mesh);
    TEST_ASSERT_FALSE(after.console.wrote("// bed mesh"));
}

// Kept only when asked for; the zero shown is then the saved one, and it needs no mesh.
void test_a_z_offset_is_saved_when_asked_for_and_is_back_after_a_reset()
{
    static Rig rig;
    rig.boot();
    typeAndWait(rig, "SET_GCODE_OFFSET Z=-0.1");
    TEST_ASSERT_FALSE(rig.main.meshInfo().offset_unsaved);
    typeAndWait(rig, "Z_OFFSET_APPLY_ENDSTOP");
    TEST_ASSERT_TRUE(rig.main.meshInfo().offset_unsaved);
    typeAndWait(rig, "SET_GCODE_OFFSET Z_ADJUST=0.05"); // after the button: not in what is saved
    rig.mesh_store.failWrites(true);
    rig.console.type("SAVE_CONFIG");
    rig.run(3);
    TEST_ASSERT_EQUAL_STRING("!! save failed", rig.console.lastOutput());
    TEST_ASSERT_TRUE(rig.main.meshInfo().offset_unsaved);
    rig.mesh_store.failWrites(false);
    typeAndWait(rig, "SAVE_CONFIG");
    TEST_ASSERT_TRUE(rig.console.wrote("// z offset saved: -0.100"));
    TEST_ASSERT_FALSE(rig.main.meshInfo().offset_unsaved);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-4F, 0.05F, rig.main.meshInfo().z_adjust_mm);
    typeAndWait(rig, "SET_GCODE_OFFSET Z=0"); // the broom: back to the saved one
    typeAndWait(rig, "G1 X20 Z1 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(72, rig.endstops.at(2));

    static Rig after;
    bootWithFlashOf(after, rig);
    TEST_ASSERT_TRUE(after.console.wrote("// z offset: -0.100"));
    TEST_ASSERT_EQUAL_FLOAT(0.0F, after.main.meshInfo().z_adjust_mm);
    // The limit is of the whole: the saved one and the adjustment.
    probeLine(after, "SET_GCODE_OFFSET Z=-0.95");
    TEST_ASSERT_EQUAL_STRING("!! travel", after.console.lastOutput());
}

// The older copy is used; with none whole the board works without a mesh, and says why.
void test_a_spoiled_copy_of_the_mesh_is_not_used()
{
    static Rig rig;
    app::MeshBytes bytes = app::writeMesh(slope(-0.5F, 0.5F), 0.0F, 7);
    rig.mesh_store.load(0, bytes.data(), bytes.size());
    bytes = app::writeMesh(slope(0.5F, -0.5F), 0.0F, 8);
    bytes[40] ^= 1U;
    rig.mesh_store.load(1, bytes.data(), bytes.size());
    rig.boot();
    TEST_ASSERT_EQUAL_INT64(80, motorAtZero(rig, "200")); // up from the low side
    static Rig none;
    none.mesh_store.load(0, bytes.data(), bytes.size());
    none.boot();
    TEST_ASSERT_TRUE(none.console.wrote("// bed mesh: the stored one is not valid"));
    TEST_ASSERT_EQUAL_INT64(0, motorAtZero(none, "200"));
    // The record that there is none is whole: the spoiled copy beside it is nothing to report.
    static Rig removed;
    removed.mesh_store.load(1, bytes.data(), bytes.size());
    const app::MeshBytes empty = app::writeMesh(motion::BedMesh{}, 0.0F, 7);
    removed.mesh_store.load(0, empty.data(), empty.size());
    removed.boot();
    TEST_ASSERT_FALSE(removed.console.wrote("// bed mesh"));
    // Whole, and yet out of range: the planner must not get it.
    motion::BedMesh mesh;
    float z_offset = 0.0F;
    uint32_t sequence = 0;
    TEST_ASSERT_EQUAL(Status::Rejected, app::readMesh(app::writeMesh(slope(-3.0F, 0.0F), 0.0F, 1),
                                                      mesh, z_offset, sequence));
    static Rig unread;
    unread.mesh_store.failReads(true);
    unread.boot();
    TEST_ASSERT_TRUE(unread.console.wrote("// bed mesh: no storage"));
}

void test_testz_is_held_to_the_range_and_to_small_steps_near_the_bed()
{
    Rig rig;
    startProbing(rig);
    probeLine(rig, "TESTZ Z=0.1");
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    probeLine(rig, "ACCEPT");
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    probeLine(rig, "TESTZ Z=-4.5");
    TEST_ASSERT_EQUAL_STRING("!! descent over 0.2 mm", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_INT64(400, rig.endstops.at(2));
    lowerTo(rig, 5);
    probeLine(rig, "TESTZ Z=-1");
    TEST_ASSERT_EQUAL_STRING("!! descent over 0.2 mm", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_INT64(80, rig.endstops.at(2));
    for (int i = 0; i < 10; ++i) {
        probeLine(rig, "TESTZ Z=-0.2");
    }
    TEST_ASSERT_EQUAL_INT64(-80, rig.endstops.at(2));
    probeLine(rig, "TESTZ Z=-0.05");
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    probeLine(rig, "TESTZ Z=-");
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_INT64(-80, rig.endstops.at(2));
    probeLine(rig, "ACCEPT");
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.probeInfo().z);
}

void test_the_signs_of_testz_halve_the_way_to_the_nearest_height()
{
    Rig rig;
    startProbing(rig);
    lowerTo(rig, 1);
    probeLine(rig, "TESTZ Z=-");
    TEST_ASSERT_EQUAL_INT64(0, rig.endstops.at(2));
    probeLine(rig, "TESTZ Z=+");
    TEST_ASSERT_EQUAL_INT64(8, rig.endstops.at(2));
    TEST_ASSERT_EQUAL_STRING("// Z position: 0.000 --> 0.100 <-- 0.200", rig.console.lastOutput());
    probeLine(rig, "TESTZ Z=-");
    TEST_ASSERT_EQUAL_INT64(4, rig.endstops.at(2));
    probeLine(rig, "TESTZ Z=++");
    TEST_ASSERT_EQUAL_INT64(8, rig.endstops.at(2));
    probeLine(rig, "TESTZ Z=--");
    TEST_ASSERT_EQUAL_INT64(4, rig.endstops.at(2));
    const auto probe = rig.main.probeInfo();
    TEST_ASSERT_TRUE(probe.active && probe.has_lower && probe.has_upper);
    TEST_ASSERT_FLOAT_WITHIN(1e-4F, 0.0F, probe.lower);
    TEST_ASSERT_FLOAT_WITHIN(1e-4F, 0.05F, probe.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-4F, 0.1F, probe.upper);
    // More heights than are kept: the near ones are not the ones forgotten.
    for (int i = 0; i < 40; ++i) {
        probeLine(rig, "TESTZ Z=-0.01");
    }
    probeLine(rig, "TESTZ Z=+");
    TEST_ASSERT_FLOAT_WITHIN(1e-3F, -0.345F, rig.main.probeInfo().z);
}

// Every height is reached from above, with the play of the screw on one side.
void test_a_way_up_passes_the_height_and_comes_back()
{
    Rig rig;
    startProbing(rig);
    lowerTo(rig, 1);
    rig.console.type("TESTZ Z=0.1");
    int64_t highest = 0;
    rig.run(2);
    for (uint32_t i = 0; i < 2'000 && !rig.motion.idle(); ++i) {
        rig.run(1);
        highest = rig.endstops.at(2) > highest ? rig.endstops.at(2) : highest;
    }
    rig.run(2);
    TEST_ASSERT_INT64_WITHIN(2, 64, highest);
    TEST_ASSERT_EQUAL_INT64(24, rig.endstops.at(2));
}

void test_abort_lifts_and_keeps_the_mesh_in_use()
{
    Rig rig;
    const motion::BedMesh before = slope(-0.5F, -0.5F);
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.motion.setMesh(&before));
    rig.run(1);
    probeLine(rig, "BED_MESH_CALIBRATE PROBE_COUNT=2");
    lowerTo(rig, 1);
    TEST_ASSERT_EQUAL_INT64(16, rig.endstops.at(2)); // the bed itself, not corrected
    probeLine(rig, "ACCEPT");
    lowerTo(rig, 0);
    probeLine(rig, "ABORT");
    TEST_ASSERT_EQUAL_STRING("// bed mesh: aborted", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_INT64(400, rig.endstops.at(2));
    typeAndWait(rig, "G1 X100 Z0 F6000");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT64(-40, rig.endstops.at(2));
}

void test_a_probing_starts_only_homed_and_at_rest_and_its_lines_only_in_it()
{
    Rig rig;
    rig.boot(false);
    probeLine(rig, "BED_MESH_CALIBRATE");
    TEST_ASSERT_EQUAL_STRING("!! not homed", rig.console.lastOutput());
    for (const char* line : {"TESTZ Z=-0.1", "ACCEPT", "ABORT"}) {
        probeLine(rig, line);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! rejected", rig.console.lastOutput(), line);
    }
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    rig.job_file.content = "BED_MESH_CALIBRATE\n";
    typeAndWait(rig, "M998 X0 Y0 Z0");
    rig.console.type("SDCARD_PRINT_FILE FILENAME=a.gcode");
    rig.run(10);
    TEST_ASSERT_TRUE(rig.main.jobResult() == core::JobResult::Error);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_a_probing_takes_no_other_motion_and_keeps_the_flash_locked_at_rest()
{
    Rig rig;
    startProbing(rig);
    for (const char* line :
         {"G1 X1 F600", "G28", "M84", "M998 Z0", "M25", "M24", "G92 Z0", "M400", "SAVE_CONFIG",
          "UPDATE_TOOLHEAD", "BED_MESH_CALIBRATE", "SDCARD_PRINT_FILE FILENAME=a.gcode"}) {
        rig.web.type(line);
        rig.run(2);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! busy", rig.web.lastOutput(), line);
    }
    for (const char* line : {"M104 S0", "M114", "G90"}) {
        typeAndWait(rig, line);
    }
    TEST_ASSERT_TRUE(rig.interlock.claimFlash() != Status::Ok);
    TEST_ASSERT_EQUAL(core::Activity::Probing, rig.main.facets().activity);
    TEST_ASSERT_TRUE(rig.main_drivers.enabled());
}

void test_a_driver_lost_at_rest_ends_the_probing()
{
    Rig rig;
    startProbing(rig);
    lowerTo(rig, 1);
    rig.tmc.powerCycle(1);
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.main.probeInfo().active);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_TRUE(rig.console.wrote("!! driver"));
}

void test_a_toolhead_lost_at_rest_leaves_abort_as_the_way_out()
{
    Rig rig;
    startProbing(rig);
    lowerTo(rig, 1);
    rig.tool_mute = true;
    rig.run(100);
    TEST_ASSERT_EQUAL(core::Activity::Probing, rig.main.facets().activity);
    for (const char* line : {"TESTZ Z=-0.1", "ACCEPT"}) {
        probeLine(rig, line);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! toolhead link down", rig.console.lastOutput(), line);
    }
    probeLine(rig, "ABORT");
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_TRUE(rig.console.wrote("// bed mesh: aborted"));
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_INT64(16, rig.endstops.at(2));
    TEST_ASSERT_EQUAL(Status::Ok, rig.interlock.claimFlash());
}

void test_a_toolhead_lost_in_a_move_of_the_probing_is_a_stop()
{
    Rig rig;
    rig.boot();
    rig.console.type("BED_MESH_CALIBRATE PROBE_COUNT=2");
    rig.run(3);
    rig.tool_mute = true;
    for (uint32_t i = 0; i < 100 && !rig.main_latch.tripped(); ++i) {
        rig.run(1);
    }
    TEST_ASSERT_TRUE(rig.main_latch.tripped());
    rig.run(2);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
}

void test_an_estop_ends_the_probing()
{
    Rig rig;
    startProbing(rig);
    rig.console.type("TESTZ Z=-1");
    rig.run(3);
    rig.console.type("M112");
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(core::Activity::None, rig.main.facets().activity);
    TEST_ASSERT_FALSE(rig.main.probeInfo().active);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

// The last ACCEPT waits for the move before it, and must not come before the motion takes a mesh.
void test_an_accept_typed_during_the_move_is_kept_for_its_end()
{
    Rig rig;
    startProbing(rig);
    for (int i = 0; i < 4; ++i) {
        lowerTo(rig, 1);
        rig.console.type("TESTZ Z=-0.2");
        rig.run(1);
        rig.console.type("ACCEPT"); // the last one passes to the motion a mesh
        settle(rig);
        settle(rig);
    }
    TEST_ASSERT_EQUAL_STRING("// bed mesh: done", rig.console.lastOutput());
}

void test_e_past_the_longest_line_is_refused_on_a_move_of_the_axes_too()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    for (const char* line : {"G1 X10 E2000 F600", "G1 X0.001 E-2000 F600"}) {
        rig.console.type(line);
        rig.run(1);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! travel", rig.console.lastOutput(), line);
    }
    TEST_ASSERT_EQUAL(core::Activity::None, rig.main.facets().activity);
}

void test_an_estop_drops_the_e_not_yet_taken()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.extruded.full = true;
    typeAndWait(rig, "G1 E5 F600");
    rig.run(20);
    rig.console.type("M112");
    rig.run(2);
    rig.extruded.full = false;
    rig.run(20);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL_INT32(0, rig.extruded.steps);
}

void test_the_toolhead_locks_to_the_main_board_clock()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_FALSE(rig.main.toolheadSynced());
    TEST_ASSERT_FALSE(rig.tool.synced());
    runUntilSynced(rig);
}

// The map the toolhead holds puts a main board time where its own clock will read it.
void test_the_map_of_the_toolhead_matches_the_two_clocks()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.run(400);
    const proto::ClockEstimator& estimate = rig.tool.clockEstimate();
    const uint32_t main_low = static_cast<uint32_t>(rig.clock.now().count());
    const core::Tick local =
        estimate.map().toToolhead(estimate.extend(main_low, rig.tool_clock.now()));
    TEST_ASSERT_UINT64_WITHIN(2, rig.tool_clock.now().count(), local.count());
}

void test_a_restarted_toolhead_locks_again()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.restartToolhead();
    TEST_ASSERT_FALSE(rig.tool.synced());
    rig.run(25);
    TEST_ASSERT_FALSE(rig.main.toolheadSynced());
    runUntilSynced(rig);
}

void test_a_lost_link_reads_unsynced()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.bus.cut();
    rig.run(100);
    TEST_ASSERT_FALSE(rig.main.toolheadSynced());
    TEST_ASSERT_FALSE(rig.tool.synced());
}

// The toolhead alone, the main board's frames made by hand.
void test_only_a_follow_up_of_the_last_sync_makes_a_pair()
{
    Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    const auto pair = [&](uint8_t seq, uint8_t follow_seq, bool with_sync) {
        rig.clock.advance(proto::SYNC_PERIOD);
        rig.tool_clock.advance(proto::SYNC_PERIOD);
        const uint32_t at = static_cast<uint32_t>(rig.clock.now().count());
        if (with_sync) {
            (void)rig.bus.a().send(proto::makeSync(rig.clock.now(), seq));
        }
        (void)rig.bus.a().send(proto::makeFollowUp(at, follow_seq));
        rig.tool.poll();
    };
    for (uint8_t i = 0; i < 40; ++i) {
        pair(i, static_cast<uint8_t>(i + 1U), true);  // of another SYNC
        pair(i, static_cast<uint8_t>(i + 2U), false); // of a SYNC that was lost
    }
    TEST_ASSERT_FALSE(rig.tool.synced());
    for (uint8_t i = 100; i < 115; ++i) {
        pair(i, i, true);
        pair(i, i, false); // twice: the SYNC is paired once
    }
    TEST_ASSERT_FALSE(rig.tool.synced());
    pair(115, 115, true);
    TEST_ASSERT_TRUE(rig.tool.synced());
}

// The stream as the toolhead would play it: net steps, and the main board tick of each anchor.
struct StreamEar
{
    proto::Replay replay;
    int32_t steps = 0;
    uint32_t frames = 0;
    std::vector<uint32_t> anchors;

    void hear(const hal::CanFrame& f)
    {
        const proto::MessageType type = proto::classify(f);
        if (type == proto::MessageType::Resume || type == proto::MessageType::StepBeat) {
            ++frames;
        } else if (type == proto::MessageType::StepAnchor) {
            ++frames;
            if (!proto::anchorEnd(f)) {
                replay.anchor(proto::anchorTick(f));
                anchors.push_back(proto::anchorTick(f));
            }
        } else if (type == proto::MessageType::StepSegment) {
            ++frames;
            const proto::Segment segment = proto::segmentOf(f);
            steps += segment.reverse ? -static_cast<int32_t>(segment.count) : segment.count;
        }
    }
};

void listen(Rig& rig, StreamEar& ear)
{
    rig.bus.a().on_delivered = [&ear](const hal::CanFrame& f) { ear.hear(f); };
}

void test_a_move_with_e_waits_for_the_map()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 E1 F600");
    rig.run(2);
    TEST_ASSERT_TRUE(rig.console.wrote("!! toolhead not synced"));
    TEST_ASSERT_EQUAL_INT32(0, rig.extruded.steps);
    typeAndWait(rig, "G1 X1 F600"); // the other moves are not affected
    TEST_ASSERT_EQUAL_FLOAT(1.0F, rig.main.position(0));
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E1 F600");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_INT32(400, rig.extruded.steps);
}

void test_the_stream_of_a_file_is_the_filament_it_asks_for()
{
    Rig rig;
    StreamEar ear;
    rig.boot();
    runUntilSynced(rig);
    listen(rig, ear);
    StepCounter counter(validConfig());
    runFile("test/data/extrusion.gcode", rig, counter);
    rig.run(100);
    TEST_ASSERT_INT32_WITHIN(1, 2000, ear.steps);
    TEST_ASSERT_FALSE(ear.anchors.empty());
    const uint32_t start = static_cast<uint32_t>(rig.steps.startTick().count());
    const uint32_t end = static_cast<uint32_t>(rig.clock.now().count());
    TEST_ASSERT_TRUE(ear.anchors.back() > start && ear.anchors.back() < end);
}

void test_an_estop_stops_the_stream()
{
    Rig rig;
    StreamEar ear;
    rig.boot();
    runUntilSynced(rig);
    listen(rig, ear);
    rig.console.type("G1 E50 F600");
    rig.run(400);
    TEST_ASSERT_TRUE(ear.frames > 0);
    rig.console.type("M112");
    rig.run(2);
    const uint32_t heard = ear.frames;
    rig.run(200);
    TEST_ASSERT_EQUAL_UINT32(heard, ear.frames);
}

void test_a_map_with_no_follow_up_is_dropped()
{
    Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    const auto pass = [&](uint8_t seq, bool follow_up) {
        rig.clock.advance(proto::SYNC_PERIOD);
        rig.tool_clock.advance(proto::SYNC_PERIOD);
        const uint32_t at = static_cast<uint32_t>(rig.clock.now().count());
        (void)rig.bus.a().send(proto::makeSync(rig.clock.now(), seq));
        if (follow_up) {
            (void)rig.bus.a().send(proto::makeFollowUp(at, seq));
        }
        rig.tool.poll();
    };
    for (uint8_t i = 0; i < 20; ++i) {
        pass(i, true);
    }
    TEST_ASSERT_TRUE(rig.tool.synced());
    for (uint8_t i = 20; i < 28; ++i) {
        pass(i, false);
    }
    TEST_ASSERT_TRUE(rig.tool.synced());
    for (uint8_t i = 28; i < 32; ++i) {
        pass(i, false);
    }
    TEST_ASSERT_FALSE(rig.tool.synced());
}

// A toolhead that resets and answers at once keeps the link up and has lost the map.
void test_a_lost_map_stops_a_move_that_extrudes()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X100 E5 F600");
    rig.run(20);
    TEST_ASSERT_EQUAL(core::TopState::Active, rig.main.state());
    rig.restartToolhead();
    rig.run(30);
    TEST_ASSERT_EQUAL(core::TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(core::EstopReason::LinkLost, rig.main_latch.reason());
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead not synced"));
}

void test_a_lost_map_leaves_a_move_with_no_e_running()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E1 F600"); // an extrusion that is over is not a move under way
    finishMoves(rig);
    rig.console.type("G1 X100 F600");
    rig.run(20);
    rig.restartToolhead();
    rig.run(30);
    TEST_ASSERT_EQUAL(core::TopState::Active, rig.main.state());
}

} // namespace

// The steps the toolhead made, signed.
int32_t madeSteps(const Rig& rig)
{
    int32_t n = 0;
    for (const hal::StepAt& s : rig.tool_steps.made) {
        n += s.reverse ? -1 : 1;
    }
    return n;
}

// The reasons of the stops the toolhead reports, as the main board hears them.
void hearStops(Rig& rig, std::vector<proto::StreamStop>& stops)
{
    rig.bus.b().on_delivered = [&stops](const hal::CanFrame& f) {
        if (proto::classify(f) == proto::MessageType::StreamStopped) {
            stops.push_back(proto::streamStopOf(f));
        }
    };
}

void runUntilStepping(Rig& rig)
{
    for (uint32_t i = 0; i < 2'000 && rig.tool_steps.made.size() < 100; ++i) {
        rig.run(1);
    }
    TEST_ASSERT_TRUE(rig.tool_steps.made.size() >= 100);
}

void test_the_toolhead_steps_at_the_times_of_the_plan()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E5 F600");
    finishMoves(rig);
    rig.run(100);
    TEST_ASSERT_EQUAL_size_t(rig.extruded.taken.size(), rig.tool_steps.made.size());
    TEST_ASSERT_EQUAL_INT32(2000, madeSteps(rig));
    const uint32_t start = static_cast<uint32_t>(rig.steps.startTick().count());
    for (size_t i = 0; i < rig.tool_steps.made.size(); ++i) {
        const uint32_t main = rig.tool_steps.made[i].tick - TOOL_AHEAD; // the two clocks agree
        TEST_ASSERT_UINT32_WITHIN(20, start + static_cast<uint32_t>(rig.extruded.taken[i]), main);
    }
}

void test_the_toolhead_makes_the_filament_of_a_file()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    StepCounter counter(validConfig());
    runFile("test/data/extrusion.gcode", rig, counter);
    rig.run(100);
    TEST_ASSERT_INT32_WITHIN(1, 2000, madeSteps(rig));
}

void test_two_runs_close_together_lose_no_step()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    uint32_t resumes = 0;
    rig.bus.a().on_delivered = [&resumes](const hal::CanFrame& f) {
        resumes += proto::classify(f) == proto::MessageType::Resume ? 1U : 0U;
    };
    typeAndWait(rig, "G1 E1 F600");
    for (uint32_t i = 0; i < 2'000 && rig.extruded.steps < 400; ++i) {
        rig.run(1);
    }
    rig.run(1); // a pass is 10 ms: the sink has sent, the toolhead has steps left
    TEST_ASSERT_TRUE(madeSteps(rig) < 400);
    typeAndWait(rig, "G1 E2 F600");
    finishMoves(rig);
    rig.run(100);
    TEST_ASSERT_EQUAL_UINT32(2, resumes);
    TEST_ASSERT_EQUAL_INT32(800, madeSteps(rig));
}

void test_a_stalled_toolhead_stops_and_reports()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    std::vector<proto::StreamStop> stops;
    hearStops(rig, stops);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.tool_stalled = true;
    const core::Tick until = rig.tool_clock.now() + core::Ticks(60'000); // 30 ms
    while (rig.tool_clock.now() < until) {
        rig.run(1);
    }
    const size_t made = rig.tool_steps.made.size();
    rig.tool_stalled = false;
    rig.run(200);
    TEST_ASSERT_EQUAL_size_t(made, rig.tool_steps.made.size());
    TEST_ASSERT_EQUAL_size_t(1, stops.size());
    TEST_ASSERT_TRUE(stops[0] == proto::StreamStop::Deadline);
}

void test_an_estop_stops_the_steps()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    std::vector<proto::StreamStop> stops;
    hearStops(rig, stops);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.console.type("M112");
    rig.run(2);
    const size_t made = rig.tool_steps.made.size();
    rig.run(200);
    TEST_ASSERT_EQUAL_size_t(made, rig.tool_steps.made.size());
    TEST_ASSERT_TRUE(stops.empty());
}

// The second output has its own origin, and the steps of E follow it.
// Every stop of a move stops the extruder (#231). No step of the stopped run is made afterwards.
void expectNoMoreSteps(Rig& rig)
{
    const size_t made = rig.tool_steps.made.size();
    rig.run(300);
    TEST_ASSERT_EQUAL_size_t(made, rig.tool_steps.made.size());
}

void test_a_toolhead_that_restarts_in_an_extrusion_stops_the_move()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.restartToolhead();
    rig.run(30); // well inside the link timeout
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    // The new toolhead has no map of the clock yet, which stops a move that extrudes (#237).
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead not synced"));
    expectNoMoreSteps(rig);
}

void test_a_toolhead_that_restarts_outside_an_extrusion_stops_nothing()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X10 F600");
    rig.run(20);
    rig.restartToolhead();
    finishMoves(rig);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_a_pause_holds_the_extruder_and_resume_makes_the_rest()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E10 F600");
    runUntilStepping(rig);
    rig.console.type("M25");
    rig.run(100);
    TEST_ASSERT_TRUE(madeSteps(rig) > 0 && madeSteps(rig) < 4000);
    expectNoMoreSteps(rig);
    rig.console.type("M24");
    finishMoves(rig);
    rig.run(100);
    TEST_ASSERT_EQUAL_INT32(4000, madeSteps(rig));
}

void test_a_toolhead_estop_stops_the_extruder()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.tool.estop(EstopReason::Console);
    expectNoMoreSteps(rig);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
}

void test_a_cable_cut_stops_the_extruder_and_back_it_stays_stopped()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.bus.cut();
    rig.run(5); // past the deadline of 20 ms
    expectNoMoreSteps(rig);
    rig.bus.restore(); // what each controller kept leaves now
    expectNoMoreSteps(rig);
}

void test_a_main_board_that_goes_silent_stops_the_extruder()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.run(5, false); // as a reset of the main board: nothing more is sent
    const size_t made = rig.tool_steps.made.size();
    rig.run(100, false);
    TEST_ASSERT_EQUAL_size_t(made, rig.tool_steps.made.size());
    TEST_ASSERT_FALSE(rig.extruder.enabled()); // the link timed out
}

void test_a_second_move_after_a_rest_keeps_the_times_of_the_plan()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E5 F600");
    finishMoves(rig);
    rig.run(100);
    const size_t first = rig.tool_steps.made.size();
    typeAndWait(rig, "G1 E10 F600");
    finishMoves(rig);
    rig.run(100);
    TEST_ASSERT_EQUAL_INT32(4000, madeSteps(rig));
    const uint32_t start = static_cast<uint32_t>(rig.steps.startTick().count());
    for (size_t i = first; i < rig.tool_steps.made.size(); ++i) {
        const uint32_t main = rig.tool_steps.made[i].tick - TOOL_AHEAD;
        TEST_ASSERT_UINT32_WITHIN(20, start + static_cast<uint32_t>(rig.extruded.taken[i]), main);
    }
}

void sayStop(Rig& rig)
{
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.b().send(proto::makeStreamStopped(proto::StreamStop::LateStep)));
    rig.run(2);
}

void test_a_stopped_extruder_stops_a_move_that_extrudes()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E50 F600");
    rig.run(20);
    sayStop(rig);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_TRUE(rig.console.wrote("!! toolhead stopped the extruder: late step"));
    TEST_ASSERT_TRUE(rig.web.wrote("!! toolhead stopped the extruder: late step"));
}

void test_a_stopped_extruder_outside_a_move_is_only_said()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E1 F600"); // an extrusion that is over is not a move under way
    finishMoves(rig);
    sayStop(rig);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_TRUE(rig.console.wrote("toolhead stopped the extruder: late step"));
}

void test_a_stopped_extruder_after_an_estop_says_nothing()
{
    Rig rig;
    rig.boot();
    rig.console.type("M112");
    rig.run(2);
    sayStop(rig);
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead stopped the extruder: late step"));
}

constexpr uint32_t ALL_STEPS_OF_THE_DRIVER =
    (6U << 16U) | (proto::tmc2209::irunFor(600, 110) << 8U) | proto::tmc2209::irunFor(300, 110);

void test_the_toolhead_sets_up_its_driver_with_the_currents_of_the_main_board()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    TEST_ASSERT_EQUAL_UINT32(proto::tmc2209::MRES_16, rig.tool_tmc.mres(0));
    TEST_ASSERT_EQUAL_HEX32(ALL_STEPS_OF_THE_DRIVER, rig.tool_tmc.ihold_irun(0));
    TEST_ASSERT_FALSE(rig.extruder.enabled()); // the drivers of the main board are off
    const uint32_t writes = rig.tool_tmc.ifcnt(0);
    rig.run(500);
    TEST_ASSERT_EQUAL_UINT32(writes, rig.tool_tmc.ifcnt(0)); // set up once
}

void test_the_extruder_is_enabled_with_the_drivers_of_the_main_board()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X10 F600");
    rig.run(20);
    TEST_ASSERT_TRUE(rig.extruder.enabled());
    finishMoves(rig);
    rig.console.type("M84");
    rig.run(5);
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_a_toolhead_driver_that_does_not_answer_is_not_enabled_until_it_does()
{
    Rig rig;
    rig.tool_tmc.silence(0);
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X50 F600");
    rig.run(20);
    TEST_ASSERT_TRUE(rig.main_drivers.enabled());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
    rig.tool_tmc.silence(host::FakeTmc2209Bus::DRIVERS); // none
    rig.run(300);
    TEST_ASSERT_TRUE(rig.extruder.enabled());
}

void test_a_current_over_the_full_scale_writes_nothing_and_never_enables()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    const uint32_t writes = rig.tool_tmc.ifcnt(0);
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeDriver(5000, 300, true)));
    rig.pass(false); // before the main board says its own again
    TEST_ASSERT_EQUAL_UINT32(writes, rig.tool_tmc.ifcnt(0));
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

// The setup blocked the loop for some 19 ms and overflowed the receive ring (#269).
void test_the_toolhead_sets_up_its_driver_one_transfer_a_pass()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeDriver(500, 300, true)));
    for (uint32_t i = 0; i < 30; ++i) {
        const uint32_t before = rig.tool_tmc.transfers;
        rig.tool.poll();
        TEST_ASSERT_TRUE(rig.tool_tmc.transfers - before <= 1);
    }
    // Set up with the new currents, and enabled as the message that asked for them said.
    TEST_ASSERT_TRUE(rig.tool_tmc.ihold_irun(0) != ALL_STEPS_OF_THE_DRIVER);
    TEST_ASSERT_TRUE(rig.extruder.enabled());
}

// The three ways a driver is lost, on the toolhead, with a move that extrudes under way (#241).
void test_a_toolhead_driver_lost_in_a_move_stops_it_with_no_estop()
{
    for (int how = 0; how < 3; ++how) {
        Rig rig;
        rig.boot();
        runUntilSynced(rig);
        rig.console.type("G1 E50 F600");
        runUntilStepping(rig);
        if (how == 0) {
            rig.tool_tmc.powerCycle(0);
        } else if (how == 1) {
            rig.tool_tmc.fault(0);
        } else {
            rig.tool_tmc.silence(0);
        }
        rig.run(150);
        TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
        TEST_ASSERT_TRUE(rig.console.wrote("!! toolhead driver lost"));
        TEST_ASSERT_TRUE(rig.web.wrote("!! toolhead driver lost"));
        TEST_ASSERT_FALSE(rig.main_drivers.enabled());
        TEST_ASSERT_FALSE(rig.extruder.enabled());
        TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
        TEST_ASSERT_FALSE(rig.steps.running());
        expectNoMoreSteps(rig);
    }
}

void test_a_toolhead_driver_lost_at_rest_refuses_moves_until_m998()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "G1 E1 F600");
    finishMoves(rig);
    rig.tool_tmc.powerCycle(0);
    rig.run(150);
    TEST_ASSERT_TRUE(rig.console.wrote("!! toolhead driver lost"));
    rig.console.type("G28 X");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    rig.console.type("M998 X0");
    rig.run(150);
    TEST_ASSERT_EQUAL_UINT32(proto::tmc2209::MRES_16, rig.tool_tmc.mres(0));
    const size_t made = rig.tool_steps.made.size();
    typeAndWait(rig, "G1 E5 F600");
    finishMoves(rig);
    rig.run(100);
    TEST_ASSERT_TRUE(rig.extruder.enabled());
    TEST_ASSERT_TRUE(rig.tool_steps.made.size() > made);
}

// The main board says nothing here: what it says of its drivers is sent by hand.
void test_a_lost_toolhead_driver_is_not_set_up_while_the_drivers_are_enabled()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X10 F600");
    rig.run(20);
    finishMoves(rig);
    TEST_ASSERT_TRUE(rig.extruder.enabled());
    rig.tool_tmc.powerCycle(0);
    rig.run(150, false);
    const uint32_t writes = rig.tool_tmc.ifcnt(0);
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeDriver(600, 300, true)));
    rig.pass(false);
    TEST_ASSERT_EQUAL_UINT32(writes, rig.tool_tmc.ifcnt(0));
    TEST_ASSERT_FALSE(rig.extruder.enabled());
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeDriver(600, 300, false)));
    rig.run(20, false); // one transfer of the setup a pass
    TEST_ASSERT_EQUAL_UINT32(proto::tmc2209::MRES_16, rig.tool_tmc.mres(0));
}

// A toolhead alone, with the test as its main board.
struct FanRig
{
    host::FakeTickSource clock;
    host::VirtualCanBus bus;
    host::FakeDriverEnable extruder;
    host::FakeWatchdog watchdog{clock};
    host::FakeBoardReset reset;
    host::FakeBootloader boot;
    core::EstopLatch latch;
    host::FakeStepTimer timer;
    host::FakeTmc2209Bus tmc;
    host::FakeHeaterSensor sensor;
    host::FakeHeater heater;
    host::FakeFan part;
    host::FakeFan hotend;
    toolhead::Toolhead tool{{clock, bus.b(), extruder, watchdog, reset, boot, latch, timer, tmc,
                             sensor, heater, part, hotend},
                            {VERSION, core::Ticks(2'000'000)}};

    FanRig()
    {
        bus.a().setClock(clock);
        bus.b().setClock(clock);
        clock.advance(core::Ticks(TOOL_AHEAD));
        TEST_ASSERT_EQUAL(Status::Ok, tool.init());
    }
    void say(const hal::CanFrame& frame) { TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(frame)); }
    // `ms` passes of a millisecond, with a SYNC every 100 ms while the main board is heard.
    void run(uint32_t ms, bool heard = true)
    {
        for (uint32_t i = 0; i < ms; ++i) {
            if (heard && passes_++ % 100U == 0) {
                say(proto::makeSync(clock.now()));
            }
            clock.advance(core::Ticks(2'000));
            tool.poll();
        }
    }
    uint32_t passes_ = 0;
};

void test_the_part_cooler_is_kicked_at_a_start_from_rest_only()
{
    FanRig rig;
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT8(0, rig.part.duty());
    rig.say(proto::makeFan(100, 0, 300));
    rig.run(1);
    TEST_ASSERT_EQUAL_UINT8(255, rig.part.duty());
    rig.run(290);
    TEST_ASSERT_EQUAL_UINT8(255, rig.part.duty());
    rig.run(20);
    TEST_ASSERT_EQUAL_UINT8(100, rig.part.duty());
    rig.say(proto::makeFan(200, 0, 300)); // turning: no kick
    rig.run(1);
    TEST_ASSERT_EQUAL_UINT8(200, rig.part.duty());
    rig.say(proto::makeFan(0, 0, 300));
    rig.run(1);
    TEST_ASSERT_EQUAL_UINT8(0, rig.part.duty());
    rig.say(proto::makeFan(10, 51, 300));
    rig.run(1);
    TEST_ASSERT_EQUAL_UINT8(255, rig.part.duty());
    rig.run(310);
    TEST_ASSERT_EQUAL_UINT8(51, rig.part.duty()); // raised to the minimum
}

void test_a_lost_link_and_a_stop_turn_the_part_cooler_off()
{
    FanRig rig;
    rig.run(2);
    rig.say(proto::makeFan(100, 0, 0));
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT8(100, rig.part.duty());
    rig.run(310, false);
    TEST_ASSERT_EQUAL_UINT8(0, rig.part.duty());
    rig.run(10); // the link back brings no fan: the main board has to say it again
    TEST_ASSERT_EQUAL_UINT8(0, rig.part.duty());
    rig.say(proto::makeFan(100, 0, 0));
    rig.run(2);
    rig.say(proto::makeEstop(core::EstopReason::Console));
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT8(0, rig.part.duty());
    rig.say(proto::makeFan(100, 0, 0));
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT8(0, rig.part.duty());
}

void test_the_hotend_fan_follows_the_temperature_with_no_main_board()
{
    FanRig rig; // never a SYNC
    rig.run(20, false);
    TEST_ASSERT_EQUAL_UINT8(0, rig.hotend.duty()); // 3900 counts, 26 degC
    rig.sensor.count = 3400;                       // 71 degC
    rig.run(20, false);
    TEST_ASSERT_EQUAL_UINT8(255, rig.hotend.duty());
    rig.sensor.count = 3666; // 47 degC: still on
    rig.run(20, false);
    TEST_ASSERT_EQUAL_UINT8(255, rig.hotend.duty());
    rig.sensor.count = 3900;
    rig.run(20, false);
    TEST_ASSERT_EQUAL_UINT8(0, rig.hotend.duty());
    rig.sensor.count = 3666; // and not yet on at it
    rig.run(20, false);
    TEST_ASSERT_EQUAL_UINT8(0, rig.hotend.duty());
}

// A stop for a sensor leaves the fan on, and a latched toolhead goes on reading the hotend.
void test_the_hotend_fan_runs_latched_and_without_a_reading()
{
    FanRig rig;
    rig.run(2);
    rig.sensor.fail = true;
    rig.run(40); // three readings
    TEST_ASSERT_TRUE(rig.latch.tripped());
    TEST_ASSERT_EQUAL_UINT8(255, rig.hotend.duty());
    rig.sensor.fail = false;
    rig.run(20);
    TEST_ASSERT_EQUAL_UINT8(0, rig.hotend.duty());
    rig.sensor.count = 3400;
    rig.run(20);
    TEST_ASSERT_EQUAL_UINT8(255, rig.hotend.duty());
    rig.sensor.count = 10; // shorted
    rig.run(20);
    TEST_ASSERT_EQUAL_UINT8(255, rig.hotend.duty());
}

// The duty of the last FAN that reached the toolhead in `passes`, or -1 with none.
int fanSaid(Rig& rig, uint32_t passes)
{
    rig.fan_heard = -1;
    rig.run(passes);
    return rig.fan_heard;
}

void test_the_fan_of_a_job_is_told_to_the_toolhead()
{
    Rig rig;
    rig.boot();
    rig.tool_mute = true; // the frames are read here
    rig.console.type("M106 S128");
    TEST_ASSERT_EQUAL_INT(128, fanSaid(rig, 5));
    TEST_ASSERT_TRUE(rig.console.wrote("ok"));
    // And again with each SYNC, for a toolhead that restarted or missed one.
    TEST_ASSERT_EQUAL_INT(128, fanSaid(rig, 150));
    rig.console.type("M107");
    TEST_ASSERT_EQUAL_INT(0, fanSaid(rig, 5));
}

void test_a_stop_says_no_fan()
{
    Rig rig;
    rig.boot();
    rig.tool_mute = true;
    rig.console.type("M106 S255");
    TEST_ASSERT_EQUAL_INT(255, fanSaid(rig, 5));
    rig.console.type("M112");
    TEST_ASSERT_EQUAL_INT(-1, fanSaid(rig, 150)); // nothing: the toolhead cuts it itself
}

void test_a_lost_driver_report_lost_in_a_bus_off_is_sent_again()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X10 F600");
    rig.run(20);
    finishMoves(rig);
    rig.tool_tmc.powerCycle(0);
    rig.bus.b().loseNextFrame();
    rig.run(150, false); // the report is the one frame of the toolhead here
    rig.bus.b().forceState(hal::CanBusState::BusOff);
    rig.run(10);
    TEST_ASSERT_TRUE(rig.console.wrote("!! toolhead driver lost"));
}

void test_noise_on_the_toolhead_driver_is_not_a_loss()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.run(150);
    rig.tool_tmc.failTransfers(2);
    rig.run(150);
    TEST_ASSERT_FALSE(rig.console.wrote("!! toolhead driver lost"));
}

void test_an_extrusion_with_no_driver_set_up_stops_the_move()
{
    Rig rig;
    rig.tool_tmc.silence(0);
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 E50 F600");
    rig.run(300);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_TRUE(rig.console.wrote("!! toolhead stopped the extruder: no driver"));
}

void test_a_link_that_goes_down_disables_the_extruder()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 X10 F600");
    rig.run(20);
    TEST_ASSERT_TRUE(rig.extruder.enabled());
    rig.run(1000, false); // the main board says nothing
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_the_extruder_is_not_enabled_with_the_link_down()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.run(1000, false); // the link goes down
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeDriver(600, 300, true)));
    rig.run(2, false); // no SYNC with it: nothing would disable it again
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_an_extruder_current_over_the_full_scale_fails_the_boot()
{
    Rig rig;
    core::MachineConfig config = validConfig();
    config.extruder_run_current_ma = 1900; // accepted as a current, over what the driver gives
    const storage::BlobBytes blob = storage::writeBlob(config, 2);
    rig.store.load(0, blob.data(), blob.size());
    TEST_ASSERT_EQUAL(Status::CurrentRange, rig.main.init());
}

void test_both_boards_boot_to_idle_through_the_handshake()
{
    Rig rig;
    TEST_ASSERT_EQUAL(TopState::Init, rig.main.state());
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    TEST_ASSERT_EQUAL(TopState::Init, rig.main.state()); // INIT until the toolhead answers
    rig.run(25);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.main.link());
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.tool.link());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_without_a_toolhead_the_main_board_stays_in_init()
{
    Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    for (uint32_t i = 0; i < 100; ++i) { // the toolhead never polls: 1 s of silence
        rig.clock.advance(core::Ticks(STEP));
        rig.main.poll();
    }
    TEST_ASSERT_EQUAL(TopState::Init, rig.main.state());
}

void test_a_version_mismatch_leaves_both_boards_in_error()
{
    Rig rig(VERSION + 1);
    rig.boot();
    TEST_ASSERT_EQUAL(TopState::Error, rig.main.state());
    TEST_ASSERT_EQUAL(TopState::Error, rig.tool.state());
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    TEST_ASSERT_FALSE(rig.steps.running());
}

// The main board was flashed or restarted after the toolhead had refused its older build (#178).
void test_a_hello_of_the_same_build_takes_the_toolhead_out_of_a_mismatch()
{
    Rig rig(VERSION + 1);
    rig.boot();
    TEST_ASSERT_EQUAL(TopState::Error, rig.tool.state());
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.a().send(proto::makeHello(proto::MessageId::HelloMain, VERSION + 1)));
    rig.tool.poll();
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
}

void test_an_invalid_configuration_leaves_the_main_board_in_error()
{
    Rig rig(VERSION, false);
    TEST_ASSERT_EQUAL(Status::NoValidCopy, rig.main.init());
    TEST_ASSERT_EQUAL(TopState::Error, rig.main.state());
}

void test_init_puts_the_three_drivers_in_1_16_before_anything_moves()
{
    Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    for (size_t axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_UINT32(proto::tmc2209::MRES_16, rig.tmc.mres(axis));
        TEST_ASSERT_EQUAL_UINT32((6U << 16U) | (15U << 8U) | 7U,
                                 rig.tmc.ihold_irun(axis)); // 880 mA
    }
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_a_driver_that_does_not_answer_leaves_the_main_board_in_error()
{
    Rig rig;
    rig.tmc.silence(1);
    TEST_ASSERT_EQUAL(Status::IoError, rig.main.init());
    TEST_ASSERT_EQUAL(TopState::Error, rig.main.state());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_a_driver_that_does_not_take_its_setup_leaves_the_main_board_in_error()
{
    Rig rig;
    rig.tmc.ignoreWrites(true);
    TEST_ASSERT_EQUAL(Status::DriverMismatch, rig.main.init());
    TEST_ASSERT_EQUAL(TopState::Error, rig.main.state());
}

void test_a_console_line_moves_one_axis_and_every_step_comes_out()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600"); // 10 mm at 10 mm/s
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    TEST_ASSERT_EQUAL(core::Activity::Moving, rig.main.facets().activity);
    rig.run(1); // the part is prepared: the stream starts
    TEST_ASSERT_TRUE(rig.main_drivers.enabled());
    rig.run(150); // 1.5 s: the move takes about 1 s, then the ring drains
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL(core::Activity::None, rig.main.facets().activity);
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges()); // 10 mm at 80 steps/mm
    TEST_ASSERT_EQUAL_FLOAT(10.0F, rig.main.position(0));
    TEST_ASSERT_FALSE(rig.steps.running());
    // A second line goes back by 4 mm.
    rig.console.type("G1 X6 F600");
    rig.run(100);
    TEST_ASSERT_EQUAL_UINT32(800 + 320, rig.steps.edges());
    TEST_ASSERT_EQUAL_FLOAT(6.0F, rig.main.position(0));
}

void test_lines_the_skeleton_cannot_run_are_answered_and_change_nothing()
{
    Rig rig;
    rig.boot();
    const char* cases[][2] = {
        {"G1 F0", "ok"},          {"G1 X1", "!! parse"},     {"G1 X500 F600", "!! travel"},
        {"G1 X1 F0", "!! speed"}, {"G29", "!! unsupported"}, {"G1 X", "!! parse"},
    };
    for (const auto& c : cases) {
        rig.console.type(c[0]);
        rig.run(1);
        TEST_ASSERT_EQUAL_STRING(c[1], rig.console.lastOutput());
        TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
        TEST_ASSERT_FALSE(rig.steps.running());
    }
}

// The state task may look between any two buffers: the stream is stopped only once the pins are
// past the last pulse.
void test_a_state_task_as_fast_as_the_ring_does_not_cut_the_end_of_a_move()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.main.poll();
    for (uint32_t i = 0; i < 4'000 && rig.main.state() == TopState::Active; ++i) {
        rig.buffer();
        rig.main.poll();
    }
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
}

// A ring that runs dry after the last pulse has left the pins lost nothing.
void test_a_stream_that_stops_after_the_move_has_drained_completes_it()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.main.poll();
    rig.motion.service();
    rig.main.poll(); // starts the stream
    for (uint32_t i = 0; i < 4'000 && !rig.motion.idle(); ++i) {
        rig.buffer(); // the state task does not look meanwhile
    }
    rig.steps.abort();
    rig.main.poll();
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
    TEST_ASSERT_EQUAL_FLOAT(10.0F, rig.main.position(0));
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
}

void test_a_step_stream_that_stops_by_itself_is_an_estop()
{
    Rig rig;
    rig.boot();
    rig.extruder.enable();
    rig.console.type("G1 X10 F600");
    rig.run(50);
    rig.steps.abort(); // the ring ran dry: nothing asked for the stop
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(EstopReason::StepStream, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_a_move_queued_behind_an_estop_is_rejected()
{
    Rig rig;
    rig.boot();
    rig.console.type("M112");
    rig.console.type("G1 X10 F600"); // read in the same pass, before the state is ESTOP
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

// Two sources of commands: the serial console and the web (#182).
void test_each_answer_goes_to_the_console_that_asked()
{
    Rig rig;
    rig.boot();
    const size_t serial = rig.console.answers();
    rig.web.type("M998 X0 Y0 Z0");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.web.lastOutput());
    TEST_ASSERT_EQUAL(serial, rig.console.answers());
    const size_t web = rig.web.answers();
    rig.console.type("BOGUS");
    rig.run(1);
    TEST_ASSERT_EQUAL(web, rig.web.answers());
    TEST_ASSERT_TRUE(rig.console.answers() > serial);
}

void test_a_line_that_waits_answers_its_own_console_and_the_other_is_busy()
{
    Rig rig;
    rig.boot();
    rig.console.type("M998 X0 Y0 Z0");
    rig.console.type("G1 X10 F600");
    rig.web.type("M400"); // waits for the move
    rig.run(1);
    const size_t web = rig.web.answers();
    rig.console.type("G1 X0 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(web, rig.web.answers());
    const size_t serial = rig.console.answers();
    rig.run(20'000);
    TEST_ASSERT_EQUAL_STRING("ok", rig.web.lastOutput());
    TEST_ASSERT_EQUAL(serial, rig.console.answers());
}

void test_a_stop_from_either_console_passes_a_waiting_line()
{
    Rig rig;
    rig.boot();
    rig.console.type("M998 X0 Y0 Z0");
    rig.console.type("G1 X10 F600");
    rig.console.type("M400");
    rig.run(1);
    rig.web.type("M112");
    rig.run(1);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL_STRING("ok", rig.web.lastOutput());
    TEST_ASSERT_EQUAL_STRING("!! estop", rig.console.lastOutput()); // the held line's answer
}

void test_a_line_that_answers_no_command_goes_to_both_consoles()
{
    Rig rig;
    rig.boot();
    rig.console.type("M998 X0 Y0 Z0");
    rig.console.type("G1 X10 F600");
    rig.run(1);
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        rig.tmc.powerCycle(a);
    }
    rig.run(20'000);
    TEST_ASSERT_EQUAL_STRING_LEN("!!", rig.web.lastOutput(), 2);
    TEST_ASSERT_EQUAL_STRING(rig.console.lastOutput(), rig.web.lastOutput());
}

// The jog of the browser is relative; the lines of the serial keep their own meaning (#182).
void test_a_relative_jog_of_the_web_does_not_change_the_serial()
{
    Rig rig;
    rig.boot();
    rig.console.type("M998 X0 Y0 Z0");
    rig.web.type("SAVE_GCODE_STATE NAME=_ui_movement");
    rig.web.type("G91");
    rig.web.type("G1 X10 F600");
    rig.run(20'000);
    TEST_ASSERT_EQUAL_STRING("ok", rig.web.lastOutput());
    rig.console.type("G1 X5 F600"); // absolute, while the web is still relative
    rig.run(20'000);
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.position(0));
    rig.web.type("G1 X10"); // still relative, with the feed of the web
    rig.run(20'000);
    TEST_ASSERT_EQUAL_FLOAT(15.0F, rig.main.position(0));
    rig.web.type("RESTORE_GCODE_STATE NAME=_ui_movement");
    rig.web.type("G1 X2 F600");
    rig.run(20'000);
    TEST_ASSERT_EQUAL_STRING("ok", rig.web.lastOutput());
    TEST_ASSERT_EQUAL_FLOAT(2.0F, rig.main.position(0));
}

void test_the_feed_of_one_console_is_not_the_other_one_s()
{
    Rig rig;
    rig.boot();
    rig.console.type("M998 X0 Y0 Z0");
    rig.web.type("G1 X1 F600");
    rig.run(20'000);
    rig.console.type("G1 X2"); // the serial has given no feed
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! parse", rig.console.lastOutput());
}

void test_a_restore_with_nothing_saved_is_refused()
{
    Rig rig;
    rig.boot();
    rig.console.type("SAVE_GCODE_STATE");
    rig.web.type("RESTORE_GCODE_STATE"); // the save above is of the other console
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.web.lastOutput());
}

// The other console's held line does not keep this one from its own modes.
void test_the_modes_of_a_console_change_while_the_other_one_waits()
{
    Rig rig;
    rig.boot();
    rig.console.type("M998 X0 Y0 Z0");
    rig.web.type("SAVE_GCODE_STATE");
    rig.web.type("G91");
    rig.console.type("G1 X10 F600");
    rig.console.type("M400"); // held
    rig.run(1);
    for (const char* mode : {"RESTORE_GCODE_STATE", "M83", "M82"}) {
        rig.web.type(mode);
        rig.run(1);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("ok", rig.web.lastOutput(), mode);
    }
    rig.web.type("G1 X1 F600"); // anything else still waits its turn
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.web.lastOutput());
}

// The session of the browser over the board itself (#182, #185).
class WebPort final : public web::IMachine
{
  public:
    explicit WebPort(Rig& rig) : rig_(rig) {}
    void read(web::Snapshot& out) override
    {
        out.state = rig_.main.state();
        out.homed_mask = rig_.main.facets().homed_mask;
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            out.position[a] = rig_.main.position(a);
            out.gcode_position[a] = rig_.main.position(a) - rig_.main.offset(a);
        }
    }
    bool submit(const char* line) override
    {
        rig_.web.type(line);
        return true;
    }
    bool start(const char* path) override
    {
        rig_.main.startFromWeb(path);
        return true;
    }
    bool answer(char* out, size_t capacity) override { return rig_.web.takeOutput(out, capacity); }
    void stop() override { rig_.main.estop(core::EstopReason::Console); }
    void restart() override {}

  private:
    Rig& rig_;
};

class NoFiles final : public web::IFiles
{
  public:
    bool request(const web::FileCall& /*call*/) override { return false; }
    bool done(web::FileDone& /*out*/) override { return false; }
    void release() override {}
};

class LastMessage final : public web::ISink
{
  public:
    void send(uint8_t /*client*/, const char* message, size_t /*length*/) override
    {
        std::snprintf(text, sizeof text, "%s", message);
    }
    char text[web::Session::REPLY] = {};
};

void test_the_jog_of_the_interface_moves_the_axis_and_leaves_the_modes()
{
    static Rig rig;
    rig.boot();
    static WebPort port(rig);
    static NoFiles files;
    static web::FileCall queue[web::Session::FILE_QUEUE];
    static char document[64];
    static char answer[64 + web::Settings::ENVELOPE];
    static web::Settings settings(document, sizeof document, answer, sizeof answer);
    static web::Session session(port, files, queue, settings);
    static LastMessage sink;
    rig.console.type("M998 X0 Y0 Z0");
    rig.run(1);
    const char* jog = "{\"method\":\"printer.gcode.script\",\"id\":1,\"params\":{\"script\":"
                      "\"SAVE_GCODE_STATE NAME=_ui_movement\\nG91\\nG1 X10 F600\\n"
                      "RESTORE_GCODE_STATE NAME=_ui_movement\"}}";
    for (int clicks = 0; clicks < 2; ++clicks) {
        session.receive(0, jog, std::strlen(jog), sink);
        for (int i = 0; i < 8; ++i) {
            rig.run(1);
            session.poll(rig.clock.now(), sink);
        }
        TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(sink.text, "\"id\":1,\"result\""), sink.text);
    }
    rig.run(40'000);
    TEST_ASSERT_EQUAL_FLOAT(20.0F, rig.main.position(0)); // relative: the second jog added to it
    rig.web.type("G1 X5 F600");                           // and absolute again after it
    rig.run(40'000);
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.position(0));
}

// A clock that extends a narrow counter loses a wrap that nobody read (core::TickExtender).
void test_the_toolhead_reads_its_clock_at_every_pass_with_no_main_board()
{
    // A clock of its own: the fake watchdog reads the one it is given.
    host::FakeTickSource clock;
    host::FakeTickSource watchdog_clock;
    host::VirtualCanBus bus;
    host::FakeDriverEnable extruder;
    host::FakeWatchdog watchdog(watchdog_clock);
    host::FakeBoardReset reset;
    host::FakeBootloader boot;
    core::EstopLatch latch;
    host::FakeStepTimer timer;
    host::FakeTmc2209Bus tmc;
    host::FakeHeaterSensor sensor;
    host::FakeHeater heater;
    host::FakeFan fan;
    toolhead::Toolhead tool({clock, bus.b(), extruder, watchdog, reset, boot, latch, timer, tmc,
                             sensor, heater, fan, fan},
                            {VERSION, core::Ticks(2'000'000)});
    TEST_ASSERT_EQUAL(Status::Ok, tool.init());
    for (uint32_t pass = 0; pass < 3; ++pass) {
        const uint32_t before = clock.reads();
        tool.poll(); // INIT, the link down: no SYNC has come
        TEST_ASSERT_TRUE(clock.reads() > before);
    }
    tool.estop(EstopReason::Watchdog);
    tool.poll();
    const uint32_t before = clock.reads();
    tool.poll(); // ESTOP
    TEST_ASSERT_TRUE(clock.reads() > before);
}

// The flow of the bench: the toolhead latched, the main board ready again.
void test_m999_from_idle_restarts_a_latched_toolhead()
{
    Rig rig;
    rig.boot();
    rig.tool_latch.trip(EstopReason::Remote); // latched with the main board none the wiser
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    rig.console.type("M999");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_TRUE(rig.tool_reset.count() > 0);
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_reset.count()); // the main board does not restart
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

// #95: the request of the main board takes the toolhead to the bootloader, the driver off first.
void test_a_boot_request_takes_the_toolhead_to_the_bootloader()
{
    Rig rig;
    rig.boot();
    rig.extruder.enable();
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeBootRequest()));
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT32(1, rig.tool_boot.count());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
    TEST_ASSERT_EQUAL_UINT32(0, rig.tool_reset.count());
}

// #98: the toolhead that restarts under a main board in IDLE passes the handshake again, with no
// restart of the main board.
void test_a_restarted_toolhead_passes_the_handshake_again_under_a_main_board_in_idle()
{
    Rig rig;
    rig.boot();
    rig.tool_latch.trip(EstopReason::Remote);
    rig.run(3);
    rig.console.type("M999");
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT32(1, rig.tool_reset.count());
    rig.restartToolhead();
    TEST_ASSERT_EQUAL(TopState::Init, rig.tool.state());
    rig.run(25);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_reset.count());
    TEST_ASSERT_TRUE(rig.main.toolheadKnown());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.toolheadState());
}

// A toolhead that answers from ESTOP is told apart from one that is ready.
void test_the_main_board_tells_a_latched_toolhead_from_a_ready_one()
{
    Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    TEST_ASSERT_FALSE(rig.main.toolheadKnown()); // nothing heard yet
    rig.run(25);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.toolheadState());
    rig.tool_latch.trip(EstopReason::Remote); // latched with the main board none the wiser
    rig.run(25);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.toolheadState());
}

// The main board that restarts finds the toolhead in ESTOP: it still leaves INIT, so that M999 can
// be typed, and it knows what it found.
void test_a_main_board_that_restarts_finds_the_toolhead_latched()
{
    Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    rig.tool_latch.trip(EstopReason::Remote);
    rig.run(25);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.toolheadState());
}

// Only from its own IDLE (state §5).
void test_m999_is_rejected_out_of_idle_and_sends_nothing()
{
    Rig moving;
    moving.boot();
    moving.console.type("G1 X10 F600");
    moving.run(5);
    TEST_ASSERT_EQUAL(TopState::Active, moving.main.state());
    moving.console.type("M999");
    moving.main.poll();
    TEST_ASSERT_EQUAL_STRING("!! rejected", moving.console.lastOutput());
    hal::CanFrame sent;
    while (moving.bus.b().receive(sent)) {
        TEST_ASSERT_TRUE(proto::classify(sent) != proto::MessageType::Reset);
    }

    Rig stopped;
    stopped.boot();
    stopped.console.type("M112");
    stopped.console.type("M999"); // the same pass: the latch is set, the state not written yet
    stopped.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", stopped.console.lastOutput());
    stopped.console.type("M999");
    stopped.run(2);
    TEST_ASSERT_EQUAL_STRING("!! rejected", stopped.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT32(0, stopped.tool_reset.count());
}

void test_m999_that_cannot_be_sent_is_answered_with_an_error()
{
    Rig rig;
    rig.boot();
    rig.bus.a().setSlowRecovery(true);
    rig.bus.a().forceState(hal::CanBusState::BusOff);
    rig.console.type("M999");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! error", rig.console.lastOutput());
}

// ADR 0014: the stream never runs without the claim, and a flash write refuses the move.
void test_motion_holds_the_flash_lock_from_the_start_to_the_stop_of_the_stream()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.interlock.motionHeld());
    TEST_ASSERT_EQUAL(Status::Rejected, rig.interlock.claimFlash());
    rig.run(150);
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
    rig.console.type("G1 X20 F600");
    rig.run(1);
    rig.console.type("M112");
    rig.run(2);
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
}

void test_a_move_is_refused_while_a_flash_write_holds_the_lock()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.interlock.claimFlash());
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    rig.interlock.releaseFlash();
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_one_line_moves_the_three_axes()
{
    const uint32_t steps[3] = {800, 400, 80};
    for (uint8_t axis = 0; axis < 3; ++axis) {
        Rig rig;
        rig.steps.watch(motion::stepLane(axis));
        rig.boot();
        rig.console.type("G1 X10 Y5 Z1 F600");
        rig.run(1);
        TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
        rig.run(150);
        TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
        TEST_ASSERT_EQUAL_UINT32(steps[axis], rig.steps.edges());
        TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(steps[axis]) / 80.0F, rig.main.position(axis));
    }
}

void test_a_second_move_while_moving_joins_the_queue()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(10);
    rig.console.type("G1 X20 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    TEST_ASSERT_EQUAL_FLOAT(20.0F, rig.main.position(0)); // where the last accepted line ends
    rig.run(250);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(1600, rig.steps.edges());
}

void test_a_line_while_the_ring_drains_is_put_out_too()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(3);
    for (uint32_t i = 0; i < 4'000 && rig.motion.ready(); ++i) {
        rig.buffer(); // until the last part is written
        rig.main.poll();
    }
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state()); // the pins are not past the end yet
    TEST_ASSERT_TRUE(rig.steps.edges() < 800);
    rig.console.type("G1 X0 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.run(150);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(1600, rig.steps.edges());
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
}

void test_a_full_queue_holds_a_line_and_takes_it_later()
{
    Rig rig;
    rig.boot();
    fillQueue(rig);
    const size_t said = rig.console.outputCount();
    const char* last = rig.console.lastOutput();
    rig.console.type("G1 X2 F600");
    rig.main.poll();
    TEST_ASSERT_EQUAL(said, rig.console.outputCount()); // no answer yet
    TEST_ASSERT_EQUAL_PTR(last, rig.console.lastOutput());
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.position(0));
    rig.console.type("G1 X3");
    rig.main.poll();
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.console.lastOutput()); // one line at a time
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_FLOAT(2.0F, rig.main.position(0));
}

void test_an_estop_before_the_stream_starts_leaves_it_stopped()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.main.poll(); // accepted, not prepared yet
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_TRUE(rig.interlock.motionHeld());
    rig.console.type("M112");
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
}

void test_a_speed_over_the_axis_limit_is_limited()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F90000");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
}

void test_a_motion_task_that_falls_behind_is_an_estop()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X200 F6000");
    rig.run(3);
    TEST_ASSERT_TRUE(rig.steps.running());
    rig.serve = false;
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    // The silent planner is seen before the ring runs dry (#26).
    TEST_ASSERT_EQUAL(EstopReason::Watchdog, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

// The planner hangs: the output is cut after 20 ms without a pass of it, not when the parts it
// prepared ahead have run out, which took 0.27 to 0.41 s on the bench (#26).
void test_a_hung_planner_stops_the_output_in_twenty_milliseconds()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X200 F6000");
    rig.run(3);
    TEST_ASSERT_TRUE(rig.steps.running());
    rig.serve = false;
    rig.run(1); // 10 ms since the last pass of the planner
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
    TEST_ASSERT_TRUE(rig.steps.running());
    rig.run(1); // 20 ms
    TEST_ASSERT_TRUE(rig.main_latch.tripped());
    TEST_ASSERT_EQUAL(EstopReason::Watchdog, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

// A planner that runs is never taken for hung, with a move under way for a long time.
void test_a_planner_that_runs_is_never_taken_for_hung()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X200 F600");
    rig.run(500);
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
}

void test_the_console_estop_stops_both_boards_during_a_move()
{
    Rig rig;
    rig.boot();
    rig.extruder.enable(); // something for the toolhead to cut
    rig.console.type("G1 X10 F600");
    rig.run(50); // half a second into the move
    const uint32_t before = rig.steps.edges();
    TEST_ASSERT_TRUE(before > 0 && before < 800);

    rig.console.type("M112");
    rig.main.poll(); // the effects are in the same pass, before the state task writes ESTOP
    TEST_ASSERT_TRUE(rig.main_latch.tripped());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());

    rig.run(10);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(core::Activity::None, rig.main.facets().activity);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
    TEST_ASSERT_EQUAL(EstopReason::Remote, rig.tool_latch.reason());
    TEST_ASSERT_EQUAL_UINT32(before, rig.steps.edges()); // no step after the stop
}

void test_a_toolhead_estop_stops_the_main_board_without_an_echo()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(20);
    rig.tool.estop(EstopReason::Watchdog);
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL(EstopReason::Remote, rig.main_latch.reason());
    hal::CanFrame frame;
    TEST_ASSERT_FALSE(rig.bus.b().receive(frame)); // the main board did not send it back
}

void test_nothing_starts_in_estop()
{
    Rig rig;
    rig.boot();
    rig.main.estop(EstopReason::Console);
    rig.run(5);
    rig.console.type("G1 X10 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_the_estop_frame_is_delivered_after_a_bus_off()
{
    Rig rig;
    rig.boot();
    rig.extruder.enable();
    rig.bus.a().forceState(hal::CanBusState::BusOff);
    rig.main.estop(EstopReason::Console);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled()); // the local stop does not wait for the bus
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    rig.run(3); // poll recovers the controller and the pending frame goes out
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_the_estop_frame_waits_for_a_recovery_that_takes_time()
{
    Rig rig;
    rig.boot();
    rig.bus.a().forceState(hal::CanBusState::BusOff);
    rig.bus.a().setSlowRecovery(true);
    rig.main.estop(EstopReason::Console);
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state()); // the controller is still bus-off
    rig.bus.a().forceState(hal::CanBusState::Active);
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
}

void test_a_main_estop_frame_lost_in_a_bus_off_is_sent_again()
{
    Rig rig;
    rig.boot();
    rig.extruder.enable();
    rig.bus.a().loseNextFrame();
    rig.main.estop(EstopReason::Console);
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_FALSE(rig.extruder.enabled());
}

void test_a_toolhead_estop_frame_lost_in_a_bus_off_is_sent_again()
{
    Rig rig;
    rig.boot();
    rig.bus.b().loseNextFrame();
    rig.tool.estop(EstopReason::Watchdog);
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_the_toolhead_link_drops_after_300_ms_of_silence_and_returns_with_sync()
{
    Rig rig;
    rig.boot();
    rig.run(25, false); // the main board stops talking: 250 ms
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.tool.link());
    rig.run(10, false); // 350 ms in all
    TEST_ASSERT_EQUAL(core::LinkState::Down, rig.tool.link());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state()); // no heater to cut, nothing else follows
    rig.run(15);
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.tool.link());
}

void test_only_a_latched_estop_leaves_by_the_reset_command()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeReset()));
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT32(0, rig.tool_reset.count()); // IDLE ignores it
    rig.main.estop(EstopReason::Console);
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeReset()));
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT32(1, rig.tool_reset.count());
}

void test_the_watchdogs_expire_without_polling_and_not_with_it()
{
    Rig rig;
    rig.boot();
    rig.run(300);
    TEST_ASSERT_FALSE(rig.main_dog.expired());
    TEST_ASSERT_FALSE(rig.tool_dog.expired());
    rig.clock.advance(core::Ticks(2'000'000));
    rig.tool_clock.advance(core::Ticks(2'000'000));
    TEST_ASSERT_TRUE(rig.main_dog.expired());
    TEST_ASSERT_TRUE(rig.tool_dog.expired());
}

void test_nothing_allocates_after_initialisation()
{
    Rig rig;
    rig.boot();
    heap_trap::reset();
    heap_trap::arm();
    rig.console.type("G1 X5 F600");
    rig.run(100);
    rig.console.type("G1 X1 F600");
    rig.run(10);
    rig.console.type("M112");
    rig.run(10);
    heap_trap::disarm();
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(0, heap_trap::violations());
}

void test_pause_and_resume_are_rejected_at_rest()
{
    Rig rig;
    rig.boot();
    for (const char* line : {"M25", "M24"}) {
        rig.console.type(line);
        rig.run(1);
        TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
        TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    }
}

void test_a_paused_move_holds_with_the_drivers_on_and_resumes()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(30);
    rig.console.type("M24"); // no pause to leave
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    rig.console.type("M25");
    rig.console.type("M24"); // still braking: the sender repeats it
    rig.main.poll();
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    rig.console.type("M25");
    rig.run(20);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    const uint32_t held = rig.steps.edges();
    TEST_ASSERT_TRUE(held > 0 && held < 800);
    rig.run(200); // longer than the whole move
    TEST_ASSERT_EQUAL_UINT32(held, rig.steps.edges());
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    TEST_ASSERT_TRUE(rig.main_drivers.enabled());
    TEST_ASSERT_TRUE(rig.interlock.motionHeld());
    rig.console.type("M24");
    rig.run(150);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
    TEST_ASSERT_FALSE(rig.main_latch.tripped());
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
}

// The move is accepted and the stream has not started.
void test_a_pause_right_behind_the_move_holds_it_whole()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.console.type("M25");
    rig.run(50);
    TEST_ASSERT_EQUAL_UINT32(0, rig.steps.edges());
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    TEST_ASSERT_TRUE(rig.main_drivers.enabled()); // a paused move holds its position
    rig.console.type("G1 X20 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT32(0, rig.steps.edges());
    rig.console.type("M24");
    rig.run(250);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(1600, rig.steps.edges());
}

void test_the_estop_stops_a_paused_board()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(30);
    rig.console.type("M25");
    rig.run(20);
    const uint32_t held = rig.steps.edges();
    rig.console.type("M112");
    rig.run(3);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
    rig.console.type("M24");
    rig.run(20);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT32(held, rig.steps.edges());
}

void test_a_move_of_an_axis_that_is_not_homed_is_refused()
{
    Rig rig;
    rig.boot(false);
    rig.console.type("G1 X10 F600");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("!! not homed", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    rig.console.type("M998 X0");
    rig.console.type("G1 X10 Y5 F600"); // Y is not homed: the whole line is refused
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("!! not homed", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT8(1, rig.main.facets().homed_mask);
    TEST_ASSERT_FALSE(rig.steps.running());
}

// Declared and moved in the same pass, before the motion task has run.
void test_a_move_starts_from_the_declared_position()
{
    Rig rig;
    rig.boot(false);
    rig.console.type("M998 X100");
    rig.console.type("G1 X110 F600");
    rig.run(150);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
    TEST_ASSERT_EQUAL_FLOAT(110.0F, rig.main.position(0));
}

void test_a_position_outside_the_travel_is_not_declared()
{
    Rig rig;
    rig.boot(false);
    rig.console.type("M998 X10 Y500");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
}

// The planner holds 256 blocks of 5 mm: a longer line would be refused by it even empty, and stay
// at the head of the request ring for ever (#127).
void test_a_line_too_long_for_the_planner_is_refused_and_the_board_stays_idle()
{
    core::MachineConfig c = validConfig();
    for (core::AxisConfig& a : c.axes) {
        a.min_mm = -2000.0F; // the widest range validate() allows
        a.max_mm = 2000.0F;
    }
    Rig rig(VERSION, false);
    const storage::BlobBytes blob = storage::writeBlob(c, 1);
    rig.store.load(0, blob.data(), blob.size());
    rig.boot();
    rig.console.type("G1 X1500 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! travel", rig.console.lastOutput());
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    rig.console.type("G1 X10 F600"); // and the next line is not stuck behind it
    rig.run(150);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
}

// A stop from the other board that cancels the start is that board's: nothing goes back (#129).
void test_a_remote_stop_that_cancels_the_start_is_not_sent_back()
{
    Rig rig;
    rig.boot();
    rig.steps.stopDuringStart(rig.main_latch, true);
    rig.console.type("G1 X10 F600");
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(EstopReason::Remote, rig.main_latch.reason());
    TEST_ASSERT_FALSE(rig.tool_latch.tripped()); // no ESTOP frame reached the toolhead
}

// A stop that lands before the start looks at it must not leave the drivers enabled for the rest of
// the pass (#129).
void test_a_stop_that_lands_before_the_start_does_not_enable_the_drivers()
{
    Rig rig;
    rig.boot();
    rig.steps.stopDuringStart(rig.main_latch, false);
    rig.console.type("G1 X10 F600");
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_drivers.enables());
    TEST_ASSERT_FALSE(rig.steps.running());
}

// The legs of a homing run on a machine whose axes move by the pulses that reach the pins: each
// axis is placed at some distance from its switch, which the firmware does not know (ADR 0017,
// #32).
namespace
{

constexpr int64_t MM = 80; // steps per millimetre of validConfig()

// Passes until the board is IDLE again, or `limit` of them. The line typed is read in the first.
uint32_t runUntilIdle(Rig& rig, uint32_t limit = 6000)
{
    rig.run(2);
    uint32_t passes = 2;
    while (rig.main.state() != TopState::Idle && passes < limit) {
        rig.pass();
        ++passes;
    }
    return passes;
}

} // namespace

void test_g28_homes_an_axis_to_within_a_step_of_its_switch()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.setLatency(200); // 100 us from the edge to the abort
    rig.endstops.place(0, 80 * MM);
    rig.console.type("G28 X");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    TEST_ASSERT_EQUAL(core::Activity::Homing, rig.main.facets().activity);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(1, rig.main.facets().homed_mask);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.position(0));
    TEST_ASSERT_INT64_WITHIN(1, 0, rig.endstops.at(0));
    TEST_ASSERT_EQUAL_UINT32(2, rig.endstops.fires(0)); // the fast pass and the slow pass
    TEST_ASSERT_EQUAL_UINT32(0, rig.endstops.fires(1));
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
}

// A switch that fires before the stream starts: the start would drive the axis into it. The slow
// approach, armed by the state task between two passes, is the leg where that can happen.
void test_a_switch_that_fires_before_the_start_puts_no_stream_out()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 80 * MM);
    rig.endstops.fire_at_arm = true; // the fast approach
    rig.console.type("G28 X");
    rig.run(20);
    TEST_ASSERT_TRUE(rig.steps.running()); // the retract
    uint32_t starts = 0;
    rig.steps.during_start = [&] {
        ++starts;
        return false;
    };
    rig.endstops.fire_at_arm = true; // the slow approach
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL_UINT32(0, starts);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

// The interrupt of the switch preempts the state task between its two reads.
void test_a_trigger_between_the_reads_of_the_state_task_is_no_estop()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 80 * MM);
    rig.console.type("G28 X");
    rig.run(20);
    TEST_ASSERT_TRUE(rig.steps.running());
    rig.steps.during_running = [&] {
        if (rig.endstops.fire()) {
            rig.steps.during_running = nullptr;
        }
    };
    rig.run(2);
    TEST_ASSERT_NOT_EQUAL(TopState::Estop, rig.main.state());
}

void test_a_trigger_during_the_start_is_no_estop()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 80 * MM);
    bool cancelled = false;
    rig.steps.during_start = [&] {
        if (cancelled) {
            return false;
        }
        cancelled = rig.endstops.fire();
        return cancelled;
    };
    rig.console.type("G28 X");
    rig.run(20);
    TEST_ASSERT_TRUE(cancelled);
    TEST_ASSERT_NOT_EQUAL(TopState::Estop, rig.main.state());
}

void test_g28_alone_homes_the_three_axes_from_wherever_they_are()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.setLatency(200);
    rig.endstops.place(0, 120 * MM);
    rig.endstops.place(1, 2 * MM);
    rig.endstops.place(2, 200 * MM);
    rig.console.type("G28");
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(7, rig.main.facets().homed_mask);
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.position(axis));
        TEST_ASSERT_INT64_WITHIN(1, 0, rig.endstops.at(axis));
        TEST_ASSERT_EQUAL_UINT32(2, rig.endstops.fires(axis));
    }
}

void test_a_move_after_homing_is_true_to_a_step()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.setLatency(200);
    rig.endstops.place(0, 33 * MM);
    rig.console.type("G28 X");
    runUntilIdle(rig);
    const int64_t homed = rig.endstops.at(0);
    rig.console.type("G1 X10 F600");
    rig.run(2);
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL_INT64(homed + 10 * MM, rig.endstops.at(0));
}

void test_ten_homings_from_different_places_agree_within_a_step()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.setLatency(200);
    int64_t lowest = 0;
    int64_t highest = 0;
    for (int64_t i = 0; i < 10; ++i) {
        rig.endstops.place(0, (7 + 19 * i) * MM + 3 * i); // not whole millimetres
        rig.console.type("G28 X");
        rig.run(2);
        runUntilIdle(rig);
        TEST_ASSERT_EQUAL_UINT8(1, rig.main.facets().homed_mask);
        const int64_t at = rig.endstops.at(0);
        lowest = i == 0 || at < lowest ? at : lowest;
        highest = i == 0 || at > highest ? at : highest;
    }
    TEST_ASSERT_TRUE(highest - lowest <= 1);
}

void test_a_switch_pressed_at_the_start_is_backed_off_and_homed()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.setLatency(200);
    rig.endstops.place(0, -2 * MM); // past the edge, pressed
    rig.console.type("G28 X");
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL_UINT8(1, rig.main.facets().homed_mask);
    TEST_ASSERT_INT64_WITHIN(1, 0, rig.endstops.at(0));
}

void test_a_switch_that_is_not_found_fails_the_homing()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 1000 * MM); // farther than the travel and the margin
    rig.console.type("G28 X");
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL_STRING("!! homing", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_EQUAL_UINT32(0, rig.endstops.fires(0));
    TEST_ASSERT_FALSE(rig.interlock.motionHeld());
}

void test_an_axis_that_fails_leaves_the_ones_before_it_homed()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 50 * MM);
    rig.endstops.place(1, 1000 * MM);
    rig.console.type("G28 X Y");
    runUntilIdle(rig);
    TEST_ASSERT_EQUAL_STRING("!! homing", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT8(1, rig.main.facets().homed_mask);
}

void test_an_estop_during_homing_drops_the_marks()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL_UINT8(7, rig.main.facets().homed_mask);
    rig.endstops.place(0, 100 * MM);
    rig.console.type("G28 X");
    rig.run(150);
    TEST_ASSERT_EQUAL(core::Activity::Homing, rig.main.facets().activity);
    rig.console.type("M112");
    rig.run(2);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_FALSE(rig.steps.running());
}

void test_g28_is_refused_without_switches_and_waits_for_a_move()
{
    Rig rig;
    rig.boot();
    rig.endstops.wire(false);
    rig.console.type("G28");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! unsupported", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    rig.endstops.wire(true);
    rig.endstops.place(0, 100 * MM);
    rig.console.type("G1 X5 F600");
    rig.run(2);
    rig.console.type("G28 X");
    rig.run(1);
    TEST_ASSERT_EQUAL(core::Activity::Moving, rig.main.facets().activity);
    rig.run(100);
    TEST_ASSERT_EQUAL(core::Activity::Homing, rig.main.facets().activity);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_nothing_joins_or_pauses_a_homing()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 100 * MM);
    rig.console.type("G28 X");
    rig.run(150);
    rig.console.type("M25");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(core::Activity::Homing, rig.main.facets().activity);
    rig.console.type("G1 X5 F600"); // held until the homing ends
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput()); // still the M25 answer
    TEST_ASSERT_EQUAL(core::Activity::Homing, rig.main.facets().activity);
}

void test_a_position_is_declared_only_at_rest()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(30);
    rig.console.type("M998 X0");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
    rig.console.type("M25");
    rig.run(20);
    rig.console.type("M998 X0");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
}

void test_an_estop_loses_the_marks()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL_UINT8(7, rig.main.facets().homed_mask);
    rig.console.type("M112");
    rig.run(2);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    rig.console.type("M998 X0");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
}

// The three ways a driver is lost, each before a move from rest.
void test_a_lost_driver_refuses_the_move_and_drops_the_marks()
{
    for (int how = 0; how < 3; ++how) {
        Rig rig;
        rig.boot();
        if (how == 0) {
            rig.tmc.powerCycle(1);
        } else if (how == 1) {
            rig.tmc.silence(2);
        } else {
            rig.tmc.fault(0);
        }
        rig.console.type("G1 X10 F600");
        rig.run(2);
        TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
        TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
        TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
        TEST_ASSERT_FALSE(rig.steps.running());
    }
}

// A driver that lost power and came back holds its motor at its reset current (#155).
void test_a_driver_lost_at_rest_is_disabled_and_reported_once()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X1 F600");
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_TRUE(rig.main_drivers.enabled());
    rig.tmc.powerCycle(0);
    rig.run(31);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    rig.console.type("M105");
    rig.run(100);
    TEST_ASSERT_TRUE(std::strcmp("!! driver", rig.console.lastOutput()) != 0);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_m998_and_a_move_enable_a_lost_driver_again()
{
    Rig rig;
    rig.boot();
    rig.tmc.powerCycle(0);
    rig.run(31);
    rig.console.type("M998 X0");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    rig.console.type("G1 X10 F600");
    rig.run(5);
    TEST_ASSERT_TRUE(rig.main_drivers.enabled());
}

void test_a_failed_configuration_leaves_the_drivers_disabled()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X1 F600");
    rig.run(100);
    rig.tmc.ignoreWrites(true); // the reads pass: only the setup fails
    rig.console.type("M998 X0");
    rig.run(1);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

// No power was lost, so GSTAT is clear: only M998 may bring the drivers back (#155).
void test_g28_is_refused_until_a_lost_driver_is_set_up_again()
{
    Rig rig;
    rig.boot();
    rig.tmc.failTransfers(3);
    rig.run(31);
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    rig.console.type("G28 X");
    rig.run(5);
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
}

void test_noise_at_rest_is_not_a_lost_driver()
{
    Rig rig;
    rig.boot();
    rig.tmc.failTransfers(2);
    rig.run(40);
    TEST_ASSERT_EQUAL_UINT8(7, rig.main.facets().homed_mask);
}

void test_m998_configures_a_driver_that_lost_power()
{
    Rig rig;
    rig.boot();
    rig.tmc.powerCycle(0);
    rig.console.type("M998 X0");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT32(proto::tmc2209::MRES_16, rig.tmc.mres(0));
    TEST_ASSERT_EQUAL_UINT8(1, rig.main.facets().homed_mask); // Y and Z were lost with it
    rig.console.type("G1 X10 F600");
    rig.run(150);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
}

void test_m998_marks_nothing_while_a_driver_is_silent()
{
    Rig rig;
    rig.boot();
    rig.tmc.silence(1);
    rig.console.type("M998 X0");
    rig.run(2);
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
}

void test_a_driver_lost_during_a_move_is_reported_at_its_end()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X0.5 F600"); // over before the drivers are asked in the move
    rig.run(2);
    rig.tmc.powerCycle(0);
    rig.run(60);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
}

void test_a_paused_move_is_dropped_when_a_driver_was_lost()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X50 F600");
    rig.run(30);
    rig.console.type("M25");
    rig.run(30);
    const uint32_t stopped_at = rig.steps.edges();
    rig.tmc.powerCycle(0);
    rig.console.type("M24");
    rig.run(100);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_EQUAL_UINT32(stopped_at, rig.steps.edges());
    // Recovered without a reset: the interlock was released and the queue dropped.
    rig.console.type("M998 X0");
    rig.run(2);
    rig.console.type("G1 X1 F600");
    rig.run(100);
    TEST_ASSERT_EQUAL_UINT32(stopped_at + 80, rig.steps.edges());
}

// Lines queued behind a move are not checked on their own: the reads of the move are what sees it.
void test_a_driver_lost_inside_a_move_stops_it()
{
    for (int how = 0; how < 2; ++how) {
        Rig rig;
        rig.boot();
        rig.console.type("G1 X20 F600");
        rig.console.type("G1 X0 F600");
        rig.console.type("G1 X20 F600");
        rig.run(30);
        if (how == 0) {
            rig.tmc.powerCycle(1);
        } else {
            rig.tmc.silence(2);
        }
        rig.run(31);
        TEST_ASSERT_FALSE(rig.main_drivers.enabled());
        TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
        TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
        TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
        const uint32_t stopped_at = rig.steps.edges();
        TEST_ASSERT_LESS_THAN_UINT32(1600, stopped_at); // inside the first line
        rig.run(100);
        TEST_ASSERT_EQUAL_UINT32(stopped_at, rig.steps.edges());
    }
}

// The toolhead stops at its deadline, as it should: the reason was already given.
void test_a_move_dropped_for_a_lost_driver_says_only_the_driver()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    std::vector<proto::StreamStop> stops;
    hearStops(rig, stops);
    rig.console.type("G1 E50 F600");
    runUntilStepping(rig);
    rig.tmc.powerCycle(1);
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_size_t(1, stops.size()); // the toolhead did report it
    TEST_ASSERT_TRUE(rig.console.wrote("!! driver"));
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead stopped the extruder: deadline"));
}

void test_a_held_move_is_dropped_when_a_driver_is_lost()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X50 F600");
    rig.run(30);
    rig.console.type("M25");
    rig.run(30);
    rig.tmc.powerCycle(0);
    rig.run(31);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_two_failed_reads_are_noise_and_three_are_a_lost_driver()
{
    Rig rig;
    rig.boot();
    rig.tmc.failTransfers(2);
    rig.console.type("G1 X50 F600");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.run(20);
    rig.tmc.failTransfers(2);
    rig.run(30);
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    rig.tmc.failTransfers(3);
    rig.run(12);
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_an_estop_during_a_read_is_not_turned_into_idle()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X50 F600");
    rig.run(5);
    rig.tmc.silence(0);
    rig.tmc.tripOnTransfer(rig.main_latch);
    // The trip comes with the next transfer, the first read of the move.
    for (int i = 0; i < 20; ++i) {
        rig.run(1);
        TEST_ASSERT_NOT_EQUAL(TopState::Idle, rig.main.state());
    }
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
}

void test_m400_is_answered_when_the_moves_have_ended()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(2);
    const size_t said = rig.console.outputCount();
    rig.console.type("M400");
    rig.run(20);
    TEST_ASSERT_EQUAL(said, rig.console.outputCount());
    rig.run(150);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_g4_is_answered_after_its_time_at_rest()
{
    Rig rig;
    rig.boot();
    rig.console.type("G4 P100");
    const size_t said = rig.console.outputCount();
    rig.run(9);
    TEST_ASSERT_EQUAL(said, rig.console.outputCount());
    rig.run(3);
    TEST_ASSERT_EQUAL(said + 1, rig.console.outputCount());
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_m112_and_m25_act_while_a_line_is_held()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X10 F600");
    rig.run(10);
    rig.console.type("M400");
    rig.run(1);
    rig.console.type("M25");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.run(50);
    TEST_ASSERT_EQUAL(motion::PauseState::Held, rig.motion.pauseState());
    rig.console.type("M112");
    rig.run(1);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_FALSE(rig.steps.running());
    TEST_ASSERT_EQUAL_STRING("!! estop", rig.console.lastOutput()); // the held M400 is dropped
}

// The stop lands after the pass has looked at the latch and before the held line is retried (#195).
void test_a_stop_inside_a_pass_answers_the_held_line_as_a_stop()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X100 F600");
    rig.run(10);
    rig.console.type("M400");
    rig.run(1);
    rig.tmc.trips = &rig.main_latch;
    for (int i = 0; i < 200 && !rig.main_latch.tripped(); ++i) {
        rig.pass();
    }
    TEST_ASSERT_TRUE(rig.main_latch.tripped());
    rig.run(1);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL_STRING("!! estop", rig.console.lastOutput());
}

void test_the_modes_and_the_offset_move_the_machine_to_the_right_place()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    rig.console.type("G1 F600");
    rig.console.type("G1 X10");
    rig.console.type("G92 X0"); // X 10 reads as 0
    rig.console.type("G1 X5");
    rig.console.type("G91");
    rig.console.type("G1 X1 E0.2");
    rig.run(1);
    TEST_ASSERT_EQUAL_FLOAT(16.0F, rig.main.position(0));
    rig.run(300);
    rig.console.type("M114");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_TRUE(rig.console.wrote("X:6.000 Y:0.000 Z:0.000"));
    TEST_ASSERT_EQUAL_UINT32(1280, rig.steps.edges());
}

void test_ignored_and_report_lines_are_answered()
{
    Rig rig;
    rig.boot();
    rig.console.type("M73 P1");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("// ignored: M73"));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.console.type("M115");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("FIRMWARE_NAME:Vertex FIRMWARE_VERSION:"));
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_m84_turns_the_drivers_off_after_the_moves_and_drops_the_marks()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X1 F600");
    rig.run(1);
    rig.console.type("M84");
    rig.run(100);
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.facets().homed_mask);
    TEST_ASSERT_EQUAL_UINT32(80, rig.steps.edges());
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_the_job_limits_apply_from_their_line_on_and_report_the_ceiling()
{
    Rig rig;
    rig.boot();
    rig.console.type("SET_VELOCITY_LIMIT VELOCITY=5");
    rig.console.type("G1 X10 F600");
    rig.run(150); // at 10 mm/s this move takes about 1 s; at 5 mm/s, 2 s
    TEST_ASSERT_EQUAL(TopState::Active, rig.main.state());
    rig.run(100);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_FALSE(rig.console.wrote("// limited"));
    rig.console.type("M204 S99999");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("// limited: ACCEL"));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.console.type("SET_VELOCITY_LIMIT VELOCITY=9999");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("// limited: VELOCITY"));
}

void test_m400_is_not_ok_on_a_stopped_board()
{
    Rig rig;
    rig.boot();
    rig.console.type("M112");
    rig.run(2);
    rig.console.type("M400");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! rejected", rig.console.lastOutput());
}

void test_m24_that_finds_a_lost_driver_answers_the_held_line_too()
{
    Rig rig;
    rig.boot();
    rig.console.type("G1 X50 F600");
    rig.run(30);
    rig.console.type("M25");
    rig.run(30);
    rig.console.type("M400");
    rig.run(1);
    const size_t said = rig.console.outputCount();
    rig.tmc.powerCycle(0);
    rig.console.type("M24");
    rig.main.poll();
    TEST_ASSERT_EQUAL(said + 2, rig.console.outputCount());
    TEST_ASSERT_EQUAL_STRING("!! driver", rig.console.lastOutput());
}

void test_a_pressure_advance_over_the_ceiling_is_limited_and_reported()
{
    Rig rig;
    rig.boot();
    rig.console.type("M900 K0.05");
    rig.run(1);
    TEST_ASSERT_FALSE(rig.console.wrote("// limited"));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    rig.console.type("SET_PRESSURE_ADVANCE ADVANCE=0.5");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("// limited: ADVANCE"));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

// The advance of the line reaches the steps of E: they pass their count and come back.
void test_an_extrusion_with_an_advance_reaches_the_toolhead_on_its_count()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    typeAndWait(rig, "M900 K0.1");
    typeAndWait(rig, "G1 X20 E5 F6000");
    finishMoves(rig);
    rig.run(200);
    TEST_ASSERT_EQUAL_INT32(2000, rig.extruded.steps);
    TEST_ASSERT_TRUE(rig.extruded.taken.size() > 2000);
    TEST_ASSERT_EQUAL_INT32(2000, madeSteps(rig));
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
}

void test_an_acceleration_under_the_floor_is_reported()
{
    Rig rig;
    rig.boot();
    rig.console.type("M204 S0.001");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("// limited: ACCEL"));
}

// #248: a segment a millisecond while the speed of E changes filled the queue of the toolhead.
void test_an_advance_through_reversals_leaves_the_toolhead_queue_half_free()
{
    Rig rig(VERSION, false);
    const storage::BlobBytes blob = storage::writeBlob(benchConfig(), 1);
    rig.store.load(0, blob.data(), blob.size());
    rig.boot();
    runUntilSynced(rig);
    rig.step = 2'000;
    typeAndWait(rig, "M83");
    typeAndWait(rig, "M900 K0.1");
    rig.tool.queueStats() = {};
    // Strokes of 100 mm in segments of 0.5 mm, out and back twice.
    int at = 0;
    int dir = 1;
    for (int i = 0; i < 800; ++i) {
        at += dir;
        dir = at == 200 || at == 0 ? -dir : dir;
        char line[48];
        std::snprintf(line, sizeof line, "G1 X%d.%d E0.025 F12000", at / 2, at % 2 * 5);
        const size_t before = rig.console.answers();
        rig.console.type(line);
        for (uint32_t n = 0; n < 20'000 && rig.console.answers() == before; ++n) {
            rig.run(1);
        }
        TEST_ASSERT_EQUAL_STRING_MESSAGE("ok", rig.console.lastOutput(), line);
    }
    finishMoves(rig);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(toolhead::ExtruderPlayer::QUEUE / 2,
                                     rig.tool.queueStats().max);
}

// Passes of the rig for `seconds` of its own clock.
uint32_t passesFor(const Rig& rig, float seconds)
{
    return static_cast<uint32_t>(seconds * 2'000'000.0f / static_cast<float>(rig.step)) + 1U;
}

void heat(Rig& rig, uint8_t celsius, float kp = 20.0f);

// A target is taken once the toolhead holds the time map, a second or so after the handshake.
void setTarget(Rig& rig, uint8_t celsius)
{
    for (uint32_t i = 0; i < 4000 && !rig.main.toolheadSynced(); ++i) {
        rig.pass();
    }
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setHotendTarget(celsius));
}

void test_the_toolhead_reports_the_temperature_and_the_report_goes_stale()
{
    static Rig rig;
    TEST_ASSERT_FALSE(rig.main.hotendReading().known);
    rig.boot();
    rig.run(passesFor(rig, 0.6f));
    TEST_ASSERT_TRUE(rig.main.hotendReading().known);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 26.4f, rig.main.hotendReading().celsius);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.main.hotendReading().power);
    rig.tool_stalled = true;
    rig.run(passesFor(rig, 2.1f));
    TEST_ASSERT_FALSE(rig.main.hotendReading().known);
}

// A frame carries the mean of the readings since the one before, not the last of them.
void test_the_reported_temperature_is_the_mean_of_the_readings()
{
    static Rig rig;
    rig.boot();
    const uint32_t half = passesFor(rig, 0.025f);
    for (uint32_t i = 0; i < 60; ++i) {
        rig.tool_sensor.count = i % 2 == 0 ? 3900 : 3400; // 26 and 71 degC
        rig.run(half);
    }
    TEST_ASSERT_TRUE(rig.main.hotendReading().known);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 49.0f, rig.main.hotendReading().celsius);
}

void test_a_bed_target_drives_the_gate()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_FALSE(rig.bed_heater.on());
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setBedTarget(60.0f));
    rig.run(passesFor(rig, 0.3f));
    TEST_ASSERT_TRUE(rig.bed_heater.on());
}

void test_an_estop_turns_the_bed_off()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setBedTarget(60.0f));
    rig.run(passesFor(rig, 0.3f));
    rig.main.estop(core::EstopReason::Console);
    TEST_ASSERT_FALSE(rig.bed_heater.on()); // at once, not at the next pass
    rig.run(passesFor(rig, 0.3f));
    TEST_ASSERT_FALSE(rig.bed_heater.on());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.main.bedTarget());
    TEST_ASSERT_TRUE(rig.console.wrote("bed target cleared"));
}

void test_a_bed_sensor_fault_is_an_estop()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setBedTarget(60.0f));
    rig.bed_sensor.count = 3847; // saturated: unplugged
    rig.run(passesFor(rig, 0.05f));
    TEST_ASSERT_EQUAL(core::TopState::Estop, rig.main.state());
    TEST_ASSERT_TRUE(rig.main_latch.reason() == core::EstopReason::ThermalSensor);
    TEST_ASSERT_TRUE(rig.console.wrote("!! bed sensor"));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.main.bedTarget());
    // A bench image receives its own frames: the stop it sent is not a fault of the hotend.
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.b().send(proto::makeEstop(core::EstopReason::ThermalSensor)));
    rig.run(passesFor(rig, 0.5f));
    TEST_ASSERT_FALSE(rig.console.wrote("toolhead: hotend"));
}

void test_a_silent_toolhead_clears_the_bed_target()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setBedTarget(60.0f));
    rig.tool_mute = true;
    rig.run(passesFor(rig, 2.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.main.bedTarget());
    TEST_ASSERT_FALSE(rig.bed_heater.on());
    TEST_ASSERT_TRUE(rig.console.wrote("bed target cleared"));
    TEST_ASSERT_EQUAL(Status::ToolheadLinkDown, rig.main.setBedTarget(60.0f));
}

void test_a_heating_bed_holds_off_flash_writes()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setBedTarget(60.0f));
    rig.run(10);
    TEST_ASSERT_EQUAL(Status::Rejected, rig.interlock.claimFlash());
    // A move under a heating bed takes the claim the bed already holds, and leaves it.
    rig.console.type("G1 X1 F600");
    rig.run(passesFor(rig, 1.0f));
    TEST_ASSERT_EQUAL(core::TopState::Idle, rig.main.state());
    TEST_ASSERT_TRUE(rig.interlock.motionHeld());
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setBedTarget(0.0f));
    rig.run(10);
    TEST_ASSERT_EQUAL(Status::Ok, rig.interlock.claimFlash());
    TEST_ASSERT_EQUAL(Status::Rejected, rig.main.setBedTarget(60.0f));
    rig.interlock.releaseFlash();
}

// Types a line and returns what the console said last, after `passes`.
const char* answer(Rig& rig, const char* line, uint32_t passes = 3)
{
    rig.console.type(line);
    rig.run(passes);
    return rig.console.lastOutput();
}

void bootWithReading(Rig& rig)
{
    rig.boot();
    runUntilSynced(rig);
    rig.run(passesFor(rig, 0.6f));
}

void test_m104_sets_the_target_and_m105_reports_it()
{
    static Rig rig;
    bootWithReading(rig);
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /0.0 B:25.0 /0.0", answer(rig, "M105"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S200.4"));
    TEST_ASSERT_EQUAL_UINT8(200, rig.main.hotendTarget());
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /200.0 B:25.0 /0.0", answer(rig, "M105"));
    TEST_ASSERT_EQUAL_STRING("!! hotend target over 245", answer(rig, "M104 S300"));
    TEST_ASSERT_EQUAL_STRING("!! hotend target over 245", answer(rig, "M104 S1000"));
    TEST_ASSERT_EQUAL_UINT8(200, rig.main.hotendTarget());
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "TURN_OFF_HEATERS"));
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
    rig.tool_stalled = true;
    rig.run(passesFor(rig, 2.1f));
    TEST_ASSERT_EQUAL_STRING("ok B:25.0 /0.0", answer(rig, "M105")); // no hotend reading
}

void test_m140_sets_the_bed_target_and_m105_reports_it()
{
    static Rig rig;
    bootWithReading(rig);
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M140 S60"));
    TEST_ASSERT_EQUAL_FLOAT(60.0f, rig.main.bedTarget());
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /0.0 B:25.0 /60.0", answer(rig, "M105"));
    TEST_ASSERT_EQUAL_STRING("!! bed target too high", answer(rig, "M140 S101"));
    TEST_ASSERT_EQUAL_FLOAT(60.0f, rig.main.bedTarget());
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M140 S0"));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.main.bedTarget());
}

void test_m190_holds_the_line_until_the_temperature()
{
    static Rig rig;
    bootWithReading(rig);
    rig.console.type("M190 S60");
    rig.run(passesFor(rig, 1.0f));
    TEST_ASSERT_EQUAL_STRING("!! busy", answer(rig, "M84"));
    rig.bed_sensor.count = 1759;   // 60 degC
    rig.run(passesFor(rig, 1.1f)); // two windows of the mean
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_FLOAT(60.0f, rig.main.bedTarget());
}

void test_turn_off_heaters_ends_an_m190()
{
    static Rig rig;
    bootWithReading(rig);
    rig.console.type("M190 S60");
    rig.run(3);
    rig.console.type("TURN_OFF_HEATERS");
    rig.run(3);
    TEST_ASSERT_TRUE(rig.console.wrote("!! bed target changed"));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.main.bedTarget());
    TEST_ASSERT_FALSE(rig.bed_heater.on());
}

void test_m109_holds_the_line_until_the_temperature()
{
    static Rig rig;
    bootWithReading(rig);
    const size_t before = rig.console.answers();
    (void)answer(rig, "M109 S100", passesFor(rig, 1.0f));
    TEST_ASSERT_EQUAL(before, rig.console.answers()); // still cold
    TEST_ASSERT_EQUAL_UINT8(100, rig.main.hotendTarget());
    TEST_ASSERT_EQUAL_STRING("!! busy", answer(rig, "M104 S50"));
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /100.0 B:25.0 /0.0", answer(rig, "M105"));
    rig.tool_sensor.count = 2450;  // about 100 degC
    rig.run(passesFor(rig, 1.1f)); // a whole period of the mean
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, rig.main.hotendReading().celsius);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M109 S0"));
}

void test_the_wait_of_m109_ends_with_the_target_or_a_stop()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "M109 S100");
    rig.console.type("TURN_OFF_HEATERS");
    rig.run(3);
    TEST_ASSERT_TRUE(rig.console.wrote("!! hotend target changed"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S0")); // the console is free again
    (void)answer(rig, "M109 S100");
    (void)answer(rig, "M112", 5);
    TEST_ASSERT_TRUE(rig.console.wrote("!! estop"));
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
}

void test_the_cooldown_cancels_an_m109_that_still_waits_for_the_moves()
{
    static Rig rig;
    bootWithReading(rig);
    rig.console.type("G1 X10 F600");
    rig.run(3);
    (void)answer(rig, "M109 S100");
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /0.0 B:25.0 /0.0", answer(rig, "M105"));
    const size_t before = rig.console.answers();
    (void)answer(rig, "TURN_OFF_HEATERS");
    TEST_ASSERT_EQUAL(before + 2, rig.console.answers()); // its ok, then the end of the M109
    TEST_ASSERT_EQUAL_STRING("!! hotend target changed", rig.console.lastOutput());
    rig.run(passesFor(rig, 2.0f));
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
}

// No room is colder than such a target: the wait would not end.
void test_m109_does_not_wait_for_a_target_under_the_floor()
{
    static Rig rig;
    bootWithReading(rig);
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M109 S20"));
    TEST_ASSERT_EQUAL_UINT8(20, rig.main.hotendTarget());
}

void test_the_cooldown_and_the_report_pass_any_line_that_waits()
{
    static Rig rig;
    bootWithReading(rig);
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S100"));
    (void)answer(rig, "G4 S5");
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /100.0 B:25.0 /0.0", answer(rig, "M105"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "TURN_OFF_HEATERS"));
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
}

void test_a_lost_driver_during_m109_clears_the_target()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "M109 S100");
    rig.tmc.powerCycle(0);
    rig.run(passesFor(rig, 1.0f));
    TEST_ASSERT_TRUE(rig.console.wrote("hotend target cleared"));
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
}

void expectThermalStop(Rig& rig, EstopReason reason, const char* said)
{
    rig.run(3);
    TEST_ASSERT_EQUAL(reason, rig.tool_latch.reason());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.tool.state());
    TEST_ASSERT_FALSE(rig.tool_heater.on());
    TEST_ASSERT_EQUAL(EstopReason::Remote, rig.main_latch.reason());
    TEST_ASSERT_TRUE(rig.console.wrote(said));
    TEST_ASSERT_TRUE(rig.web.wrote(said));
}

void test_an_open_hotend_sensor_stops_both_boards()
{
    static Rig rig;
    rig.boot();
    rig.tool_sensor.count = 4095;
    rig.run(passesFor(rig, 0.05f));
    expectThermalStop(rig, EstopReason::ThermalSensor, "!! toolhead: hotend sensor");
}

// One reading or two that are none: noise as the motors are energised (#340). Three are a fault.
void test_noise_on_the_hotend_sensor_is_not_a_fault()
{
    static Rig rig;
    rig.boot();
    setTarget(rig, 200);
    rig.run(passesFor(rig, 0.15f));
    TEST_ASSERT_TRUE(rig.tool_heater.on());
    const uint16_t good = rig.tool_sensor.count;
    const auto reading = [](uint16_t count) {
        rig.tool_sensor.count = count;
        rig.run(passesFor(rig, 0.01f) - 1U); // one sample
    };
    for (int burst = 0; burst < 10; ++burst) {
        for (int i = 0; i < 2; ++i) {
            reading(4095);
            TEST_ASSERT_FALSE(rig.tool_heater.on());
            TEST_ASSERT_FALSE(rig.tool_latch.tripped());
        }
        reading(good); // starts the count again
        TEST_ASSERT_TRUE(rig.tool_heater.on());
    }
    for (int i = 0; i < 3; ++i) {
        TEST_ASSERT_FALSE(rig.tool_latch.tripped());
        reading(4095);
    }
    expectThermalStop(rig, EstopReason::ThermalSensor, "!! toolhead: hotend sensor");
}

void test_a_failed_read_of_the_hotend_is_a_sensor_fault()
{
    static Rig rig;
    rig.boot();
    rig.tool_sensor.fail = true;
    rig.run(passesFor(rig, 0.05f));
    expectThermalStop(rig, EstopReason::ThermalSensor, "!! toolhead: hotend sensor");
}

void test_an_over_temperature_stops_both_boards()
{
    static Rig rig;
    rig.boot();
    rig.tool_sensor.count = 255;
    rig.run(passesFor(rig, 0.05f));
    expectThermalStop(rig, EstopReason::ThermalOverTemp, "!! toolhead: hotend over temperature");
}

void test_a_hotend_that_does_not_warm_stops_both_boards()
{
    static Rig rig;
    rig.boot();
    setTarget(rig, 200);
    rig.run(passesFor(rig, 0.15f));
    TEST_ASSERT_TRUE(rig.tool_heater.on());
    rig.run(passesFor(rig, 20.0f));
    expectThermalStop(rig, EstopReason::ThermalRunaway, "!! toolhead: hotend runaway");
}

// HEAT as the main board sends it: a zero first, then the target (ADR 0031). P alone, so that a
// cold hotend is at full duty.
void heat(Rig& rig, uint8_t celsius, float kp)
{
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(0, kp, 0.0f, 0.0f)));
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(celsius, kp, 0.0f, 0.0f)));
}

// The toolhead alone, under a main board that only sends SYNC: the share of the passes with the
// output on. A HEAT of the main board would replace the one the test sent.
float heaterShare(Rig& rig, float seconds)
{
    const uint32_t passes = passesFor(rig, seconds);
    const uint32_t period = passesFor(rig, 0.1f);
    uint32_t on = 0;
    for (uint32_t i = 0; i < passes; ++i) {
        if (i % period == 0) {
            TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeSync(rig.clock.now())));
        }
        rig.pass(false);
        on += rig.tool_heater.on() ? 1U : 0U;
    }
    return static_cast<float>(on) / static_cast<float>(passes);
}

void test_the_heater_takes_the_duty_of_the_pid()
{
    static Rig rig;
    rig.boot();
    heat(rig, 100, 1.0f); // about 74 degC short: 74 of 255
    (void)heaterShare(rig, 0.3f);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 0.29f, heaterShare(rig, 2.0f));
    heat(rig, 100, 0.0f);
    (void)heaterShare(rig, 0.3f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, heaterShare(rig, 1.0f));
}

// A hotend that swings between 190 and 210 degC each second, under a main board that only sends
// SYNC. Counts the PID_RESULT that arrive and keeps the last one.
struct Swing
{
    Rig& rig;
    uint32_t results = 0;
    hal::CanFrame last{};
    uint32_t on_when_cold = 0;
    uint32_t on_when_hot = 0;

    void run(uint32_t seconds)
    {
        const uint32_t second = passesFor(rig, 1.0f);
        const uint32_t period = passesFor(rig, 0.1f);
        for (uint32_t s = 0; s < seconds; ++s) {
            const bool hot = s % 2U != 0;
            rig.tool_sensor.count =
                thermal::countAt(hot ? 210.0f : 190.0f, thermal::HOTEND_THERMISTOR);
            for (uint32_t i = 0; i < second; ++i) {
                if (i % period == 0) {
                    TEST_ASSERT_EQUAL(Status::Ok,
                                      rig.bus.a().send(proto::makeSync(rig.clock.now())));
                }
                rig.pass(false);
                // After the first mean of 100 ms of this second.
                if (i > 2U * period && rig.tool_heater.on()) {
                    ++(hot ? on_when_hot : on_when_cold);
                }
                hal::CanFrame frame;
                while (rig.bus.a().receive(frame)) {
                    if (proto::classify(frame) == proto::MessageType::PidResult) {
                        ++results;
                        last = frame;
                    }
                }
            }
        }
    }
};

void calibrate(Rig& rig, uint8_t celsius)
{
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(0, 0, 0, 0)));
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(celsius, 0, 0, 0, true)));
}

void test_the_toolhead_tunes_the_hotend_by_the_relay()
{
    static Rig rig;
    rig.boot();
    calibrate(rig, 200);
    Swing swing{rig};
    swing.run(6);
    TEST_ASSERT_TRUE(swing.on_when_cold > 0);
    TEST_ASSERT_EQUAL_UINT32(0, swing.on_when_hot);
    TEST_ASSERT_EQUAL_UINT32(0, swing.results);
    swing.run(8);
    TEST_ASSERT_TRUE(swing.results > 0);
    // a = 10 degC, Tu = 2 s: Kp = 0.6 * 4 * 127.5 / (pi * 10)
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 9.74f, proto::pidResultGain(swing.last, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 9.74f, proto::pidResultGain(swing.last, 1));
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 2.44f, proto::pidResultGain(swing.last, 2));
    // Done: it stays off while the calibration is still asked for.
    swing.on_when_cold = 0;
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(200, 0, 0, 0, true)));
    swing.run(4);
    TEST_ASSERT_EQUAL_UINT32(0, swing.on_when_cold);
    // And a target of 0 forgets it.
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(0, 0, 0, 0)));
    swing.run(1);
    swing.results = 0;
    swing.run(3);
    TEST_ASSERT_EQUAL_UINT32(0, swing.results);
}

void test_a_calibration_needs_a_zero_first_and_ends_with_a_stop()
{
    static Rig rig;
    rig.boot();
    rig.restartToolhead();
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.a().send(proto::makeHello(proto::MessageId::HelloMain, VERSION)));
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(200, 0, 0, 0, true)));
    Swing swing{rig};
    swing.run(3);
    TEST_ASSERT_EQUAL_UINT32(0, swing.on_when_cold);
    calibrate(rig, 200);
    swing.run(3);
    TEST_ASSERT_TRUE(swing.on_when_cold > 0);
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeEstop(EstopReason::Remote)));
    swing.run(1);
    swing.on_when_cold = 0;
    swing.run(3);
    TEST_ASSERT_EQUAL_UINT32(0, swing.on_when_cold);
}

void test_a_target_needs_a_zero_first_and_stays_under_the_limit()
{
    static Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.a().send(proto::makeHello(proto::MessageId::HelloMain, VERSION)));
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeHeat(100, 20.0f, 0.0f, 0.0f)));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, heaterShare(rig, 0.5f));
    heat(rig, 246);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, heaterShare(rig, 0.5f));
    heat(rig, 245);
    TEST_ASSERT_TRUE(heaterShare(rig, 0.5f) > 0.5f);
}

void test_the_target_of_the_main_board_heats_the_toolhead()
{
    static Rig rig;
    rig.boot();
    setTarget(rig, 100);
    rig.run(passesFor(rig, 0.3f));
    TEST_ASSERT_TRUE(rig.tool_heater.on());
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setHotendTarget(0));
    rig.run(3);
    TEST_ASSERT_FALSE(rig.tool_heater.on());
}

void test_a_target_is_refused_over_the_limit_or_without_a_toolhead()
{
    static Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    TEST_ASSERT_EQUAL(Status::Rejected, rig.main.setHotendTarget(100)); // INIT
    static Rig up;
    up.boot();
    TEST_ASSERT_EQUAL(Status::HotendTargetRange, up.main.setHotendTarget(246));
    setTarget(up, 245);
    up.tool_stalled = true;
    up.run(passesFor(up, 0.4f));
    TEST_ASSERT_EQUAL_UINT8(0, up.main.hotendTarget());
    TEST_ASSERT_EQUAL(Status::ToolheadLinkDown, up.main.setHotendTarget(100));
    TEST_ASSERT_EQUAL(Status::Ok, up.main.setHotendTarget(0));
}

// Before the map is locked a restart of the toolhead would go unseen, and the target never taken.
void test_a_target_is_refused_until_the_toolhead_is_synced()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_FALSE(rig.main.toolheadSynced());
    TEST_ASSERT_EQUAL(Status::ToolheadNotSynced, rig.main.setHotendTarget(100));
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.setHotendTarget(0));
}

void test_a_stop_of_either_board_clears_the_target()
{
    static Rig own;
    own.boot();
    setTarget(own, 100);
    own.console.type("M112");
    own.run(3);
    TEST_ASSERT_EQUAL_UINT8(0, own.main.hotendTarget());
    TEST_ASSERT_EQUAL(Status::Rejected, own.main.setHotendTarget(100));

    static Rig other;
    other.boot();
    setTarget(other, 100);
    other.tool.estop(EstopReason::Watchdog);
    other.run(3);
    TEST_ASSERT_EQUAL_UINT8(0, other.main.hotendTarget());
    TEST_ASSERT_TRUE(other.console.wrote("hotend target cleared"));
    TEST_ASSERT_TRUE(other.web.wrote("hotend target cleared"));
}

// Back before the main board misses it, the toolhead says its map is not locked.
void test_a_toolhead_restarted_under_a_target_stays_off_and_the_target_is_cleared()
{
    static Rig rig;
    rig.boot();
    rig.run(passesFor(rig, 1.5f));
    TEST_ASSERT_TRUE(rig.main.toolheadSynced());
    setTarget(rig, 100);
    rig.run(passesFor(rig, 0.3f));
    TEST_ASSERT_TRUE(rig.tool_heater.on());
    rig.restartToolhead();
    for (uint32_t i = 0; i < 10; ++i) {
        rig.run(passesFor(rig, 0.1f));
        TEST_ASSERT_FALSE(rig.tool_heater.on());
    }
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
    TEST_ASSERT_TRUE(rig.console.wrote("hotend target cleared"));
}

void test_every_stop_turns_the_heater_off()
{
    static Rig console;
    console.boot();
    TEST_ASSERT_FALSE(console.tool_heater.on());
    setTarget(console, 100);
    console.run(passesFor(console, 0.15f));
    TEST_ASSERT_TRUE(console.tool_heater.on());
    console.console.type("M112");
    console.run(3);
    TEST_ASSERT_FALSE(console.tool_heater.on());
    heat(console, 100); // latched: ignored by the toolhead
    console.run(passesFor(console, 0.15f));
    TEST_ASSERT_FALSE(console.tool_heater.on());

    static Rig local;
    local.boot();
    setTarget(local, 100);
    local.run(passesFor(local, 0.15f));
    local.tool.estop(EstopReason::Watchdog);
    TEST_ASSERT_FALSE(local.tool_heater.on());

    static Rig boot;
    boot.boot();
    setTarget(boot, 100);
    boot.run(passesFor(boot, 0.15f));
    hal::CanFrame request;
    request.id = static_cast<uint32_t>(proto::MessageId::BootRequest);
    request.dlc = 1;
    request.data[0] = 0x02;
    TEST_ASSERT_EQUAL(Status::Ok, boot.bus.a().send(request));
    boot.pass(false);
    TEST_ASSERT_FALSE(boot.tool_heater.on());
}

// A target set with the link up, so that only the state of the toolhead can hold the heater off.
void expectNoHeat(Rig& rig, TopState state)
{
    for (uint32_t i = 0; i < 5; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeSync(rig.clock.now())));
        rig.pass(false);
        heat(rig, 100);
    }
    TEST_ASSERT_EQUAL(core::LinkState::Up, rig.tool.link());
    TEST_ASSERT_EQUAL(state, rig.tool.state());
    TEST_ASSERT_FALSE(rig.tool_latch.tripped());
    TEST_ASSERT_FALSE(rig.tool_heater.on());
}

void test_no_heat_before_the_handshake_or_in_error()
{
    static Rig before;
    TEST_ASSERT_EQUAL(Status::Ok, before.tool.init());
    expectNoHeat(before, TopState::Init);

    static Rig other(VERSION ^ 1U);
    other.boot(false);
    expectNoHeat(other, TopState::Error);
}

void test_a_lost_link_cuts_the_heater()
{
    static Rig rig;
    rig.boot();
    setTarget(rig, 100);
    rig.run(passesFor(rig, 0.15f));
    rig.run(passesFor(rig, 0.4f), false);
    TEST_ASSERT_EQUAL(EstopReason::LinkLost, rig.tool_latch.reason());
    TEST_ASSERT_FALSE(rig.tool_heater.on());
}

// What the status of the interface reads (#357).
void test_the_board_tells_the_fan_and_the_factors()
{
    Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.fanSpeed());
    TEST_ASSERT_EQUAL_FLOAT(1.0F, rig.main.speedFactor());
    TEST_ASSERT_EQUAL_FLOAT(1.0F, rig.main.flowFactor());
    for (const char* line : {"M106 S255", "M220 S50", "M221 S105"}) {
        rig.console.type(line);
        rig.run(2);
    }
    TEST_ASSERT_EQUAL_FLOAT(1.0F, rig.main.fanSpeed());
    TEST_ASSERT_EQUAL_FLOAT(0.5F, rig.main.speedFactor());
    TEST_ASSERT_EQUAL_FLOAT(1.05F, rig.main.flowFactor());
    rig.bus.cut(); // the toolhead cuts its fan by itself
    rig.run(100);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.fanSpeed());
    rig.console.type("M112");
    rig.run(2);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.fanSpeed()); // the toolhead has cut it
}

// A main board that resets and is back within the silence the toolhead allows is told apart only by
// what it says (#259). Its first answer, to a hello of before the reset, still waits in its ring.
void test_a_main_board_that_restarted_at_once_cuts_the_heater()
{
    static Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.tool.init());
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.a().send(proto::makeHello(proto::MessageId::HelloMain, VERSION)));
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeSync(rig.clock.now())));
    rig.pass(false);
    heat(rig, 100);
    rig.run(passesFor(rig, 0.15f), false);
    TEST_ASSERT_TRUE(rig.tool_heater.on());

    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    rig.run(3);
    TEST_ASSERT_FALSE(rig.tool_heater.on());
    TEST_ASSERT_EQUAL(EstopReason::LinkLost, rig.tool_latch.reason());
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
}

void test_an_answer_from_before_the_boot_does_not_end_init()
{
    static Rig rig;
    TEST_ASSERT_EQUAL(Status::Ok, rig.main.init());
    TEST_ASSERT_EQUAL(Status::Ok,
                      rig.bus.b().send(proto::makeHelloToolhead(VERSION, TopState::Idle)));
    rig.main.poll();
    TEST_ASSERT_EQUAL(TopState::Init, rig.main.state());
}

void test_a_boot_of_the_main_board_leaves_a_cold_toolhead_alone()
{
    static Rig rig;
    rig.boot();
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.a().send(proto::makeMainBoot()));
    rig.tool.poll();
    TEST_ASSERT_EQUAL(TopState::Idle, rig.tool.state());
    TEST_ASSERT_FALSE(rig.tool_latch.tripped());
}

void test_a_toolhead_that_restarts_comes_back_with_the_heater_off()
{
    static Rig rig;
    rig.boot();
    setTarget(rig, 100);
    rig.run(passesFor(rig, 0.15f));
    TEST_ASSERT_TRUE(rig.tool_heater.on());
    rig.restartToolhead();
    TEST_ASSERT_FALSE(rig.tool_heater.on());
    rig.run(passesFor(rig, 0.5f));
    TEST_ASSERT_FALSE(rig.tool_heater.on());
}

// Both sensors swinging around 200 and 60 degC, with the main board in the loop: the hotend each
// second, the bed each four.
void swingHeaters(Rig& rig, uint32_t seconds)
{
    constexpr thermal::Thermistor BED{3950.0F, 100000.0F, 33000.0F};
    const uint32_t second = passesFor(rig, 1.0F);
    for (uint32_t s = 0; s < seconds; ++s) {
        rig.tool_sensor.count =
            thermal::countAt(s % 2U != 0 ? 210.0F : 190.0F, thermal::HOTEND_THERMISTOR);
        rig.bed_sensor.count = thermal::countAt((s / 4U) % 2U != 0 ? 70.0F : 50.0F, BED);
        rig.run(second);
    }
}

void expectHeatersOff(Rig& rig)
{
    rig.run(passesFor(rig, 0.3F));
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.bedTarget());
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
    TEST_ASSERT_FALSE(rig.bed_heater.on());
    TEST_ASSERT_FALSE(rig.tool_heater.on());
}

void test_pid_calibrate_of_the_bed_answers_with_the_gains()
{
    static Rig rig;
    bootWithReading(rig);
    const size_t before = rig.console.answers();
    (void)answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60");
    TEST_ASSERT_EQUAL(before, rig.console.answers());
    TEST_ASSERT_EQUAL_FLOAT(60.0F, rig.main.bedTarget());
    TEST_ASSERT_EQUAL_STRING("ok T:26.4 /0.0 B:25.0 /60.0", answer(rig, "M105"));
    TEST_ASSERT_EQUAL_STRING("!! busy", answer(rig, "G28"));
    swingHeaters(rig, 60);
    TEST_ASSERT_TRUE(rig.console.wrote("// PID_CALIBRATE: kp="));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    expectHeatersOff(rig);
}

void test_pid_calibrate_of_the_hotend_answers_with_the_gains()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=200");
    TEST_ASSERT_EQUAL_UINT8(200, rig.main.hotendTarget());
    TEST_ASSERT_FALSE(rig.console.wrote("PID_CALIBRATE: kp="));
    swingHeaters(rig, 20);
    TEST_ASSERT_TRUE(rig.console.wrote("// PID_CALIBRATE: kp="));
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
    expectHeatersOff(rig);
}

void test_pid_calibrate_is_refused()
{
    static Rig rig;
    bootWithReading(rig);
    TEST_ASSERT_EQUAL_STRING("!! hotend target over 245",
                             answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=300"));
    TEST_ASSERT_EQUAL_STRING("!! hotend target over 245",
                             answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=0"));
    TEST_ASSERT_EQUAL_STRING("!! bed target too high",
                             answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=200"));
    TEST_ASSERT_EQUAL_STRING("!! bed target too high",
                             answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=0"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S50"));
    TEST_ASSERT_EQUAL_STRING("!! rejected",
                             answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S0"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M140 S50"));
    TEST_ASSERT_EQUAL_STRING("!! rejected",
                             answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=200"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M140 S0"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "G1 X10 F600"));
    TEST_ASSERT_EQUAL_STRING("!! rejected",
                             answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=200"));
    (void)answer(rig, "M112", 5);
    TEST_ASSERT_EQUAL_STRING("!! rejected",
                             answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=200"));
}

void test_a_calibration_ends_with_turn_off_heaters_and_with_a_stop()
{
    static Rig rig;
    bootWithReading(rig);
    for (const char* line : {"PID_CALIBRATE HEATER=heater_bed TARGET=60",
                             "PID_CALIBRATE HEATER=extruder TARGET=200"}) {
        (void)answer(rig, line);
        (void)answer(rig, "TURN_OFF_HEATERS");
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! calibration stopped", rig.console.lastOutput(), line);
        expectHeatersOff(rig);
    }
    (void)answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60");
    (void)answer(rig, "M112", 5);
    expectHeatersOff(rig);
    TEST_ASSERT_EQUAL_STRING("!! rejected", answer(rig, "M104 S50")); // nothing is held
}

void test_a_toolhead_that_restarts_ends_a_calibration()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=200");
    rig.restartToolhead();
    swingHeaters(rig, 3);
    TEST_ASSERT_TRUE(rig.console.wrote("!! calibration stopped"));
    expectHeatersOff(rig);
}

void test_a_calibration_that_does_not_end_times_out()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60");
    rig.bed_sensor.count = thermal::countAt(60.0F, {3950.0F, 100000.0F, 33000.0F});
    rig.run(passesFor(rig, 1199.0F));
    TEST_ASSERT_FALSE(rig.console.wrote("!! calibration timeout"));
    rig.run(passesFor(rig, 2.0F));
    TEST_ASSERT_TRUE(rig.console.wrote("!! calibration timeout"));
    expectHeatersOff(rig);
}

// The copy in use after a save: the newer of the two.
core::MachineConfig stored(Rig& rig, uint32_t& sequence, int& which)
{
    storage::BlobBytes a{};
    storage::BlobBytes b{};
    TEST_ASSERT_EQUAL(Status::Ok, rig.store.read(0, a.data(), a.size()));
    TEST_ASSERT_EQUAL(Status::Ok, rig.store.read(1, b.data(), b.size()));
    core::MachineConfig config{};
    TEST_ASSERT_EQUAL(Status::Ok, storage::chooseCopy(a, b, config, sequence, which));
    return config;
}

void calibrateBed(Rig& rig)
{
    (void)answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60");
    swingHeaters(rig, 60);
    TEST_ASSERT_EQUAL_STRING("ok", rig.console.lastOutput());
}

void test_save_config_writes_the_gains_to_the_other_copy_and_resets()
{
    static Rig rig;
    bootWithReading(rig);
    TEST_ASSERT_EQUAL(Status::Ok, rig.bus.b().send(proto::makePidResult(1.0F, 2.0F, 3.0F)));
    rig.run(3);
    TEST_ASSERT_EQUAL_STRING("!! rejected", answer(rig, "SAVE_CONFIG")); // nothing calibrated
    calibrateBed(rig);
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "SAVE_CONFIG"));
    uint32_t sequence = 0;
    int which = 0;
    const core::MachineConfig saved = stored(rig, sequence, which);
    TEST_ASSERT_EQUAL_UINT32(2, sequence);
    TEST_ASSERT_EQUAL(1, which);
    TEST_ASSERT_TRUE(saved.bed.pid_kp > 0.0F);
    TEST_ASSERT_TRUE(saved.bed.pid_kp < validConfig().bed.pid_kp ||
                     saved.bed.pid_kp > validConfig().bed.pid_kp);
    TEST_ASSERT_EQUAL_FLOAT(validConfig().hotend.pid_kp, saved.hotend.pid_kp);
    TEST_ASSERT_EQUAL_FLOAT(validConfig().bed_max_temp_c, saved.bed_max_temp_c);
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_reset.count()); // the answer leaves first
    // Nothing starts that the reset would cut.
    for (const char* line : {"SAVE_CONFIG", "M104 S50", "G1 X1", "UPDATE_TOOLHEAD"}) {
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! busy", answer(rig, line, 1), line);
    }
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
    rig.run(passesFor(rig, 0.2F));
    TEST_ASSERT_EQUAL_UINT32(1, rig.main_reset.count());
}

void test_save_config_is_refused_and_a_failed_write_keeps_the_copy()
{
    static Rig rig;
    bootWithReading(rig);
    calibrateBed(rig);
    // A second calibration that fails leaves the first result.
    (void)answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60");
    (void)answer(rig, "TURN_OFF_HEATERS");
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S50"));
    TEST_ASSERT_EQUAL_STRING("!! rejected", answer(rig, "SAVE_CONFIG"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S0"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "G1 X10 F600"));
    TEST_ASSERT_EQUAL_STRING("!! rejected", answer(rig, "SAVE_CONFIG"));
    rig.run(passesFor(rig, 3.0F));
    rig.store.failWrites(true);
    TEST_ASSERT_EQUAL_STRING("!! save failed", answer(rig, "SAVE_CONFIG"));
    uint32_t sequence = 0;
    int which = 0;
    (void)stored(rig, sequence, which);
    TEST_ASSERT_EQUAL_UINT32(1, sequence);
    rig.run(passesFor(rig, 0.2F));
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_reset.count());
    rig.store.failWrites(false);
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "SAVE_CONFIG"));
}

// The gate of the bed is low for each write, the targets stay and the board does not reset (#334).
void test_a_mesh_is_saved_with_the_heaters_on_and_is_back_after_a_reset()
{
    static Rig rig;
    probeMesh(rig);
    TEST_ASSERT_TRUE(rig.main.meshInfo().active && rig.main.meshInfo().unsaved);
    typeAndWait(rig, "M104 S200");
    typeAndWait(rig, "M140 S60");
    for (uint32_t i = 0; i < passesFor(rig, 2.0F) && !rig.bed_heater.on(); ++i) {
        rig.run(1);
    }
    TEST_ASSERT_TRUE(rig.bed_heater.on());
    int writes = 0;
    bool heated = false;
    rig.mesh_store.onWrite([&] {
        ++writes;
        heated = heated || rig.bed_heater.on();
    });
    typeAndWait(rig, "SAVE_CONFIG");
    TEST_ASSERT_EQUAL(2, writes); // an erase and a write
    TEST_ASSERT_FALSE(heated);
    TEST_ASSERT_FALSE(rig.main.meshInfo().unsaved);
    TEST_ASSERT_EQUAL_FLOAT(60.0F, rig.main.bedTarget());
    TEST_ASSERT_EQUAL_UINT8(200, rig.main.hotendTarget());
    TEST_ASSERT_TRUE(rig.interlock.claimFlash() != Status::Ok); // the bed has its claim again
    rig.run(passesFor(rig, 0.5F));
    TEST_ASSERT_TRUE(rig.bed_heater.on());
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_reset.count());
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());

    static Rig after;
    bootWithFlashOf(after, rig);
    TEST_ASSERT_TRUE(after.console.wrote("// bed mesh: loaded"));
    TEST_ASSERT_FALSE(after.main.meshInfo().unsaved);
    // From the Z that M998 declared over the low side, where the motor stands for -0.2 mm.
    TEST_ASSERT_EQUAL_INT64(0, motorAtZero(after, "20"));
    TEST_ASSERT_EQUAL_INT64(32, motorAtZero(after, "200"));
}

// The mesh is written hot; the gains wait for a cold machine, with its reset.
void test_save_config_of_a_mesh_and_gains_on_a_hot_machine_writes_the_mesh_alone()
{
    static Rig rig;
    probeMesh(rig);
    rig.run(passesFor(rig, 0.6F));
    calibrateBed(rig);
    TEST_ASSERT_TRUE(rig.main.meshInfo().gains_unsaved);
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S50"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "SAVE_CONFIG"));
    TEST_ASSERT_TRUE(rig.console.wrote("// gains not saved: turn the heaters off first"));
    TEST_ASSERT_FALSE(rig.main.meshInfo().unsaved);
    TEST_ASSERT_TRUE(rig.main.meshInfo().gains_unsaved);
    rig.run(passesFor(rig, 0.2F));
    TEST_ASSERT_EQUAL_UINT32(0, rig.main_reset.count());
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "M104 S0"));
    TEST_ASSERT_EQUAL_STRING("ok", answer(rig, "SAVE_CONFIG"));
    rig.run(passesFor(rig, 0.2F));
    TEST_ASSERT_EQUAL_UINT32(1, rig.main_reset.count());
}

// The next line is read before the pass that would have told the toolhead its target of 0.
void test_a_calibration_right_after_another_runs_its_own_relay()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "PID_CALIBRATE HEATER=extruder TARGET=200");
    const uint32_t second = passesFor(rig, 1.0F);
    for (uint32_t i = 0; !rig.console.wrote("PID_CALIBRATE: kp=") && i < 20U * second; ++i) {
        rig.tool_sensor.count =
            thermal::countAt((i / second) % 2U != 0 ? 210.0F : 190.0F, thermal::HOTEND_THERMISTOR);
        rig.pass();
    }
    TEST_ASSERT_TRUE(rig.console.wrote("PID_CALIBRATE: kp="));
    rig.console.type("PID_CALIBRATE HEATER=extruder TARGET=150");
    rig.tool_sensor.count = thermal::countAt(100.0F, thermal::HOTEND_THERMISTOR);
    rig.run(passesFor(rig, 1.2F));
    // A relay of its own: on, under the new target, and no result yet.
    TEST_ASSERT_EQUAL_UINT8(150, rig.main.hotendTarget());
    TEST_ASSERT_TRUE(rig.tool_heater.on());
}

// The blob was written and cannot be read back: what was said failed must not win the next boot.
void test_save_config_that_cannot_verify_leaves_no_new_copy()
{
    static Rig rig;
    bootWithReading(rig);
    calibrateBed(rig);
    rig.store.failReads(true);
    TEST_ASSERT_EQUAL_STRING("!! save failed", answer(rig, "SAVE_CONFIG"));
    rig.store.failReads(false);
    uint32_t sequence = 0;
    int which = 0;
    (void)stored(rig, sequence, which);
    TEST_ASSERT_EQUAL_UINT32(1, sequence);
}

void test_a_lost_driver_ends_a_calibration_and_says_so()
{
    static Rig rig;
    bootWithReading(rig);
    (void)answer(rig, "PID_CALIBRATE HEATER=heater_bed TARGET=60");
    rig.tmc.powerCycle(0);
    rig.run(passesFor(rig, 1.0F));
    TEST_ASSERT_TRUE(rig.console.wrote("bed target cleared"));
    TEST_ASSERT_TRUE(rig.console.wrote("!! calibration stopped"));
    expectHeatersOff(rig);
}

// --- A job from a file of the card ---------------------------------------------------------------

void startJob(Rig& rig, const std::string& content)
{
    rig.job_file.content = content;
    rig.console.type("SDCARD_PRINT_FILE FILENAME=a.gcode");
    rig.run(1); // the first line of the file is taken in the same pass
    TEST_ASSERT_TRUE(rig.console.wrote("ok"));
}

void runToJobEnd(Rig& rig)
{
    for (uint32_t i = 0; i < 20'000 && rig.main.facets().job != core::JobState::None; ++i) {
        rig.run(1);
    }
    TEST_ASSERT_EQUAL(core::JobState::None, rig.main.facets().job);
    rig.run(50);
}

// Ten short moves up and down: more than the queue holds at once, so a line of the job waits.
std::string zigzag(unsigned pairs)
{
    std::string file;
    for (unsigned i = 0; i < pairs; ++i) {
        file += "G1 X1 F600\nG1 X0 F600\n";
    }
    return file;
}

void test_a_job_runs_its_file_to_the_end_with_every_step()
{
    Rig rig;
    rig.boot();
    typeAndWait(rig, "G91"); // of the console: the file has its own modes
    startJob(rig, "; a header\nG1 X10 F6000\nG1 X20\n\nG1 X5 ; back\n");
    TEST_ASSERT_EQUAL(core::JobState::Running, rig.main.facets().job);
    TEST_ASSERT_EQUAL_STRING("a.gcode", rig.job_file.path.c_str());
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT32((10 + 10 + 15) * 80, rig.steps.edges());
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.position(0));
    TEST_ASSERT_TRUE(rig.console.wrote("job complete"));
    TEST_ASSERT_FALSE(rig.job_file.is_open);
}

// What the status of the interface reads (#363): the file's while a job is under way.
void test_the_board_tells_the_modes_of_the_job_or_of_the_web()
{
    Rig rig;
    rig.boot();
    typeAndWait(rig, "G91"); // of the serial console, which the interface does not show
    TEST_ASSERT_TRUE(rig.main.absoluteCoordinates());
    TEST_ASSERT_TRUE(rig.main.absoluteExtrude());
    rig.web.type("M83");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.main.absoluteCoordinates());
    TEST_ASSERT_FALSE(rig.main.absoluteExtrude());
    startJob(rig, "G91\nG4 P2000\n");
    rig.run(2);
    TEST_ASSERT_FALSE(rig.main.absoluteCoordinates());
    TEST_ASSERT_TRUE(rig.main.absoluteExtrude()); // M82 and M83 only, as Klipper tells it
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.absoluteCoordinates());
    TEST_ASSERT_FALSE(rig.main.absoluteExtrude());
}

void test_a_job_tells_its_file_bytes_and_time()
{
    Rig rig;
    rig.boot();
    const std::string file = "G4 P3000\n";
    startJob(rig, file);
    TEST_ASSERT_EQUAL_STRING("a.gcode", rig.main.jobInfo().file);
    TEST_ASSERT_EQUAL_UINT32(file.size(), rig.main.jobInfo().size);
    runToJobEnd(rig);
    const auto done = rig.main.jobInfo();
    TEST_ASSERT_EQUAL_UINT32(file.size(), done.position);
    TEST_ASSERT_UINT32_WITHIN(1, 3, done.total_s);
    TEST_ASSERT_UINT32_WITHIN(1, 3, done.print_s);
    TEST_ASSERT_EQUAL_STRING("", done.message);
    rig.run(passesFor(rig, 5.0F));
    TEST_ASSERT_EQUAL_UINT32(done.total_s, rig.main.jobInfo().total_s); // frozen
}

void test_the_print_time_of_a_job_excludes_its_pauses()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G4 P1000\nG4 P3000\n");
    rig.console.type("M25");
    rig.run(passesFor(rig, 5.0F));
    TEST_ASSERT_EQUAL(core::JobState::Paused, rig.main.facets().job);
    rig.console.type("M24");
    runToJobEnd(rig);
    TEST_ASSERT_UINT32_WITHIN(1, 8, rig.main.jobInfo().total_s);
    TEST_ASSERT_UINT32_WITHIN(1, 3, rig.main.jobInfo().print_s);
}

void test_a_failed_job_keeps_its_message()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G1 X5000\n");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Error);
    TEST_ASSERT_NOT_NULL(std::strstr(rig.main.jobInfo().message, "!! job error at line 1"));
}

void test_the_last_job_is_cleared_and_a_job_under_way_is_not()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G4 P2000\n");
    rig.console.type("SDCARD_RESET_FILE");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.console.lastOutput());
    TEST_ASSERT_EQUAL(core::JobState::Running, rig.main.facets().job);
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
    typeAndWait(rig, "SDCARD_RESET_FILE");
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::None);
    const auto cleared = rig.main.jobInfo();
    TEST_ASSERT_EQUAL_STRING("", cleared.file);
    TEST_ASSERT_EQUAL_UINT32(0, cleared.position);
    TEST_ASSERT_EQUAL_UINT32(0, cleared.size);
    TEST_ASSERT_EQUAL_UINT32(0, cleared.total_s);
    TEST_ASSERT_EQUAL_UINT32(0, cleared.print_s);
}

void test_the_web_starts_a_file_by_its_path()
{
    Rig rig;
    rig.boot();
    rig.job_file.content = "G4 P1000\n";
    const std::string name(90, 'n');
    rig.main.startFromWeb(name.c_str());
    rig.run(1);
    TEST_ASSERT_TRUE(rig.web.wrote("ok"));
    TEST_ASSERT_EQUAL_STRING(name.c_str(), rig.job_file.path.c_str());
    rig.main.startFromWeb("b.gcode");
    TEST_ASSERT_EQUAL_STRING("!! busy", rig.web.lastOutput());
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
}

void test_a_job_starts_from_idle_alone()
{
    Rig rig;
    rig.boot();
    startLongMove(rig);
    rig.console.type("SDCARD_PRINT_FILE FILENAME=a.gcode");
    rig.run(1);
    TEST_ASSERT_TRUE(rig.console.wrote("!!"));
    TEST_ASSERT_EQUAL(core::JobState::None, rig.main.facets().job);
    rig.console.type("CANCEL_PRINT");
    rig.run(1);
    TEST_ASSERT_EQUAL_STRING_MESSAGE("!! rejected", rig.console.lastOutput(), "no job");
}

void test_an_unknown_command_is_said_and_the_job_goes_on()
{
    Rig rig;
    rig.boot();
    startJob(rig, "T0\nM201 X500\nTIMELAPSE_TAKE_FRAME\nG1 X1 F600\n");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
    TEST_ASSERT_TRUE(rig.console.wrote("unknown command at line 3: TIMELAPSE_TAKE_FRAME"));
    TEST_ASSERT_EQUAL_UINT32(80, rig.steps.edges());
}

void expectJobError(Rig& rig, const char* said)
{
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Error);
    TEST_ASSERT_TRUE_MESSAGE(rig.console.wrote(said), said);
    const uint32_t edges = rig.steps.edges();
    rig.run(100);
    TEST_ASSERT_EQUAL_UINT32(edges, rig.steps.edges());
    TEST_ASSERT_EQUAL_FLOAT(0.0F, rig.main.bedTarget());
}

// The pause is at its place in the file: the move before it is whole, the one after not started.
void test_a_pause_of_the_file_is_taken_after_the_moves_before_it()
{
    for (const char* pause : {"M0", "M600 X10 Y10", "PAUSE", "M25"}) {
        Rig rig;
        rig.boot();
        startJob(rig, std::string("G1 X1 F600\n") + pause + "\nG1 X0 F600\n");
        rig.run(1000);
        TEST_ASSERT_EQUAL_MESSAGE(core::JobState::Paused, rig.main.facets().job, pause);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(80, rig.steps.edges(), pause);
        rig.console.type("M24");
        runToJobEnd(rig);
        TEST_ASSERT_TRUE_MESSAGE(rig.main.jobResult() == app::JobResult::Complete, pause);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(160, rig.steps.edges(), pause);
    }
}

void test_a_pause_in_the_last_line_holds_the_job()
{
    Rig rig;
    rig.boot();
    startJob(rig, "M600\n");
    rig.run(50);
    TEST_ASSERT_EQUAL(core::JobState::Paused, rig.main.facets().job);
    rig.console.type("M24");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
}

void test_a_command_that_cannot_be_skipped_ends_the_job()
{
    for (const char* line : {"G2 X1 Y1 I1", "G3 X1 Y1 I1", "G10", "G11", "G20"}) {
        Rig rig;
        rig.boot();
        startJob(rig, std::string("M140 S60\n") + line + "\nG1 X1 F600\n");
        expectJobError(rig, "!! job error at line 2");
    }
}

void test_a_refused_line_ends_the_job_and_the_heat()
{
    Rig rig;
    rig.boot();
    startJob(rig, "M140 S60\nG1 X10 F600\nG1 X999\nG1 X20\n");
    expectJobError(rig, "job error at line 3");
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    // The position said is where the head is: the move under way was braked.
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(rig.steps.edges()) / 80.0F, rig.main.position(0));
}

void test_a_card_that_fails_or_a_line_too_long_ends_the_job()
{
    {
        Rig rig;
        rig.boot();
        rig.job_file.fail_at = 20;
        startJob(rig, "G1 X1 F600\nG1 X2\nG1 X3\nG1 X4\n");
        expectJobError(rig, "read failed");
    }
    Rig rig;
    rig.boot();
    startJob(rig, "G1 X1 F600\nG1 X" + std::string(100, '1') + "\n");
    expectJobError(rig, "line too long");
}

void test_an_estop_ends_the_job_as_an_error()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G1 X100 F600\n");
    rig.run(30);
    rig.console.type("M112");
    rig.run(5);
    TEST_ASSERT_EQUAL(TopState::Estop, rig.main.state());
    TEST_ASSERT_EQUAL(core::JobState::None, rig.main.facets().job);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Error);
}

void test_a_paused_job_resumes_with_every_step()
{
    Rig rig;
    rig.boot();
    startJob(rig, zigzag(40) + "G1 X10 F600\n");
    rig.run(30);
    rig.console.type("M25");
    rig.run(100);
    TEST_ASSERT_EQUAL(core::JobState::Paused, rig.main.facets().job);
    const uint32_t held = rig.steps.edges();
    rig.run(300);
    TEST_ASSERT_EQUAL_UINT32(held, rig.steps.edges());
    rig.console.type("M24");
    rig.run(1);
    TEST_ASSERT_EQUAL(core::JobState::Running, rig.main.facets().job);
    runToJobEnd(rig);
    TEST_ASSERT_EQUAL_UINT32((40 * 2 + 10) * 80, rig.steps.edges());
}

void test_a_job_paused_in_a_wait_takes_no_line_until_it_resumes()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G4 S1\nG1 X10 F600\n");
    rig.run(10);
    rig.console.type("M25");
    rig.run(200);
    TEST_ASSERT_EQUAL(core::JobState::Paused, rig.main.facets().job);
    TEST_ASSERT_EQUAL_UINT32(0, rig.steps.edges());
    rig.console.type("M24");
    runToJobEnd(rig);
    TEST_ASSERT_EQUAL_UINT32(800, rig.steps.edges());
}

void expectCancelled(Rig& rig)
{
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Cancelled);
    TEST_ASSERT_EQUAL(TopState::Idle, rig.main.state());
    TEST_ASSERT_EQUAL_UINT8(7, rig.main.facets().homed_mask);
    const uint32_t edges = rig.steps.edges();
    TEST_ASSERT_TRUE(edges > 0 && edges < 8000);
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(edges) / 80.0F, rig.main.position(0));
    // What was queued is gone, and the way back from where the head is takes as many steps.
    typeAndWait(rig, "G1 X0 F600");
    finishMoves(rig);
    TEST_ASSERT_EQUAL_UINT32(2 * edges, rig.steps.edges());
}

void test_a_cancelled_job_stops_where_it_says_it_is()
{
    Rig rig;
    rig.boot();
    startJob(rig, "M106 S255\nG1 X100 F600\nG1 X110\n");
    rig.run(100);
    rig.console.type("CANCEL_PRINT");
    expectCancelled(rig);
    TEST_ASSERT_TRUE(rig.console.wrote("job cancelled") || rig.console.wrote("ok"));
}

void test_a_paused_job_is_cancelled()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G1 X100 F600\nG1 X110\n");
    rig.run(100);
    rig.console.type("M25");
    rig.run(100);
    rig.console.type("CANCEL_PRINT");
    expectCancelled(rig);
}

void test_an_operator_tunes_a_job_and_moves_nothing()
{
    Rig rig;
    rig.boot();
    startJob(rig, zigzag(60));
    rig.run(30);
    for (const char* line : {"M104 S0", "M220 S100", "M221 S100", "M140 S0"}) {
        typeAndWait(rig, line);
    }
    typeAndWait(rig, "M106 S128"); // needs room in the queue: waits ahead of the file
    for (const char* line : {"G1 X5", "G28", "G91", "M998 X0", "SAVE_CONFIG", "M84", "M109 S200",
                             "SDCARD_PRINT_FILE FILENAME=b.gcode"}) {
        const size_t before = rig.console.answers();
        rig.console.type(line);
        rig.run(1);
        TEST_ASSERT_TRUE_MESSAGE(rig.console.answers() > before, line);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("!! busy", rig.console.lastOutput(), line);
    }
    TEST_ASSERT_EQUAL(core::JobState::Running, rig.main.facets().job);
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
    TEST_ASSERT_EQUAL_UINT32(60 * 2 * 80, rig.steps.edges());
}

void test_a_job_homes_and_turns_the_motors_off()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 80 * 80); // 80 mm at 80 steps/mm
    startJob(rig, "G28 X\nG1 X5 F600\nM84\n");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE_MESSAGE(rig.main.jobResult() == app::JobResult::Complete,
                             rig.console.lastOutput());
    TEST_ASSERT_FALSE(rig.main_drivers.enabled());
    TEST_ASSERT_EQUAL_FLOAT(5.0F, rig.main.position(0));
}

void test_the_operator_target_replaces_the_one_a_job_waits_for()
{
    Rig rig;
    rig.boot();
    startJob(rig, "M190 S60\nG1 X1 F600\n");
    rig.run(50);
    TEST_ASSERT_EQUAL_UINT32(0, rig.steps.edges()); // the bed reads 25 degC
    typeAndWait(rig, "M140 S0");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE_MESSAGE(rig.main.jobResult() == app::JobResult::Complete,
                             rig.console.lastOutput());
    TEST_ASSERT_EQUAL_UINT32(80, rig.steps.edges());
}

void test_a_file_does_not_rewrite_the_board_that_reads_it()
{
    Rig rig;
    rig.boot();
    startJob(rig, "M400\nSAVE_CONFIG\n");
    expectJobError(rig, "job error at line 2");
}

// --- Found by the review of the job
// ---------------------------------------------------------------

void test_nothing_of_a_file_runs_after_its_own_cancel()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    startJob(rig, "CANCEL_PRINT\nM104 S200\nG1 X50 F600\n");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Cancelled);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
    TEST_ASSERT_EQUAL_UINT32(0, rig.steps.edges());
}

void test_a_cancel_does_not_wait_for_a_homing()
{
    Rig rig;
    rig.boot(false);
    rig.endstops.place(0, 200 * 80);
    startJob(rig, "G28 X\n");
    rig.run(10);
    rig.console.type("CANCEL_PRINT");
    rig.run(3);
    TEST_ASSERT_EQUAL(core::JobState::None, rig.main.facets().job);
    TEST_ASSERT_EQUAL(core::Activity::None, rig.main.facets().activity);
}

void test_heaters_off_reaches_a_target_that_waits()
{
    Rig rig;
    rig.boot(false);
    runUntilSynced(rig);
    rig.endstops.place(0, 20 * 80);
    startJob(rig, "G28 X\n");
    rig.run(5);
    rig.console.type("M104 S200"); // waits for the homing
    rig.run(1);
    rig.console.type("TURN_OFF_HEATERS");
    runToJobEnd(rig);
    TEST_ASSERT_EQUAL_UINT8(0, rig.main.hotendTarget());
}

void test_a_job_that_loses_its_heaters_ends()
{
    Rig rig;
    rig.boot();
    runUntilSynced(rig);
    startJob(rig, "M104 S200\nG4 S100\nG1 X1 F600\n");
    rig.run(20);
    rig.console.type("M25");
    rig.run(5);
    rig.bus.cut();
    rig.run(300);
    TEST_ASSERT_EQUAL(core::JobState::None, rig.main.facets().job);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Error);
}

void test_a_long_line_that_is_ignored_does_not_end_the_job()
{
    Rig rig;
    rig.boot();
    startJob(rig,
             "EXCLUDE_OBJECT_DEFINE NAME=a POLYGON=" + std::string(200, '1') + "\nG1 X1 F600\n");
    runToJobEnd(rig);
    TEST_ASSERT_TRUE(rig.main.jobResult() == app::JobResult::Complete);
    TEST_ASSERT_EQUAL_UINT32(80, rig.steps.edges());
}

void test_a_move_ended_while_its_queue_is_being_dropped_ends_the_job()
{
    Rig rig;
    rig.boot();
    startJob(rig, "G1 X100 F600\n");
    rig.run(100);
    rig.console.type("CANCEL_PRINT");
    for (uint32_t i = 0; i < 2'000 && rig.motion.pauseState() != motion::PauseState::Held; ++i) {
        rig.run(1);
    }
    rig.serve = false; // the motion task has not taken the request yet
    rig.tmc.powerCycle(0);
    rig.run(100);
    rig.serve = true;
    runToJobEnd(rig);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_main_board_that_restarted_at_once_cuts_the_heater);
    RUN_TEST(test_an_answer_from_before_the_boot_does_not_end_init);
    RUN_TEST(test_a_boot_of_the_main_board_leaves_a_cold_toolhead_alone);
    RUN_TEST(test_a_toolhead_that_restarts_comes_back_with_the_heater_off);
    RUN_TEST(test_an_advance_through_reversals_leaves_the_toolhead_queue_half_free);
    RUN_TEST(test_the_toolhead_steps_at_the_times_of_the_plan);
    RUN_TEST(test_the_toolhead_makes_the_filament_of_a_file);
    RUN_TEST(test_two_runs_close_together_lose_no_step);
    RUN_TEST(test_a_stalled_toolhead_stops_and_reports);
    RUN_TEST(test_an_estop_stops_the_steps);
    RUN_TEST(test_a_toolhead_that_restarts_in_an_extrusion_stops_the_move);
    RUN_TEST(test_a_toolhead_that_restarts_outside_an_extrusion_stops_nothing);
    RUN_TEST(test_a_pause_holds_the_extruder_and_resume_makes_the_rest);
    RUN_TEST(test_a_toolhead_estop_stops_the_extruder);
    RUN_TEST(test_a_cable_cut_stops_the_extruder_and_back_it_stays_stopped);
    RUN_TEST(test_a_main_board_that_goes_silent_stops_the_extruder);
    RUN_TEST(test_a_second_move_after_a_rest_keeps_the_times_of_the_plan);
    RUN_TEST(test_a_stopped_extruder_stops_a_move_that_extrudes);
    RUN_TEST(test_a_stopped_extruder_outside_a_move_is_only_said);
    RUN_TEST(test_a_stopped_extruder_after_an_estop_says_nothing);
    RUN_TEST(test_the_toolhead_sets_up_its_driver_with_the_currents_of_the_main_board);
    RUN_TEST(test_the_extruder_is_enabled_with_the_drivers_of_the_main_board);
    RUN_TEST(test_a_toolhead_driver_that_does_not_answer_is_not_enabled_until_it_does);
    RUN_TEST(test_a_current_over_the_full_scale_writes_nothing_and_never_enables);
    RUN_TEST(test_the_toolhead_sets_up_its_driver_one_transfer_a_pass);
    RUN_TEST(test_a_toolhead_driver_lost_in_a_move_stops_it_with_no_estop);
    RUN_TEST(test_a_toolhead_driver_lost_at_rest_refuses_moves_until_m998);
    RUN_TEST(test_a_lost_toolhead_driver_is_not_set_up_while_the_drivers_are_enabled);
    RUN_TEST(test_a_lost_driver_report_lost_in_a_bus_off_is_sent_again);
    RUN_TEST(test_noise_on_the_toolhead_driver_is_not_a_loss);
    RUN_TEST(test_an_extrusion_with_no_driver_set_up_stops_the_move);
    RUN_TEST(test_a_link_that_goes_down_disables_the_extruder);
    RUN_TEST(test_the_extruder_is_not_enabled_with_the_link_down);
    RUN_TEST(test_an_extruder_current_over_the_full_scale_fails_the_boot);
    RUN_TEST(test_both_boards_boot_to_idle_through_the_handshake);
    RUN_TEST(test_a_lost_map_stops_a_move_that_extrudes);
    RUN_TEST(test_a_lost_map_leaves_a_move_with_no_e_running);
    RUN_TEST(test_a_move_with_e_waits_for_the_map);
    RUN_TEST(test_the_stream_of_a_file_is_the_filament_it_asks_for);
    RUN_TEST(test_an_estop_stops_the_stream);
    RUN_TEST(test_a_map_with_no_follow_up_is_dropped);
    RUN_TEST(test_the_toolhead_locks_to_the_main_board_clock);
    RUN_TEST(test_the_map_of_the_toolhead_matches_the_two_clocks);
    RUN_TEST(test_a_restarted_toolhead_locks_again);
    RUN_TEST(test_a_lost_link_reads_unsynced);
    RUN_TEST(test_only_a_follow_up_of_the_last_sync_makes_a_pair);
    RUN_TEST(test_without_a_toolhead_the_main_board_stays_in_init);
    RUN_TEST(test_a_boot_request_takes_the_toolhead_to_the_bootloader);
    RUN_TEST(test_a_version_mismatch_leaves_both_boards_in_error);
    RUN_TEST(test_a_hello_of_the_same_build_takes_the_toolhead_out_of_a_mismatch);
    RUN_TEST(test_an_invalid_configuration_leaves_the_main_board_in_error);
    RUN_TEST(test_init_puts_the_three_drivers_in_1_16_before_anything_moves);
    RUN_TEST(test_a_driver_that_does_not_answer_leaves_the_main_board_in_error);
    RUN_TEST(test_a_driver_that_does_not_take_its_setup_leaves_the_main_board_in_error);
    RUN_TEST(test_a_console_line_moves_one_axis_and_every_step_comes_out);
    RUN_TEST(test_lines_the_skeleton_cannot_run_are_answered_and_change_nothing);
    RUN_TEST(test_a_state_task_as_fast_as_the_ring_does_not_cut_the_end_of_a_move);
    RUN_TEST(test_a_stream_that_stops_after_the_move_has_drained_completes_it);
    RUN_TEST(test_a_step_stream_that_stops_by_itself_is_an_estop);
    RUN_TEST(test_a_move_queued_behind_an_estop_is_rejected);
    RUN_TEST(test_each_answer_goes_to_the_console_that_asked);
    RUN_TEST(test_a_line_that_waits_answers_its_own_console_and_the_other_is_busy);
    RUN_TEST(test_a_stop_from_either_console_passes_a_waiting_line);
    RUN_TEST(test_a_line_that_answers_no_command_goes_to_both_consoles);
    RUN_TEST(test_a_relative_jog_of_the_web_does_not_change_the_serial);
    RUN_TEST(test_the_feed_of_one_console_is_not_the_other_one_s);
    RUN_TEST(test_a_restore_with_nothing_saved_is_refused);
    RUN_TEST(test_the_modes_of_a_console_change_while_the_other_one_waits);
    RUN_TEST(test_the_jog_of_the_interface_moves_the_axis_and_leaves_the_modes);
    RUN_TEST(test_the_toolhead_reads_its_clock_at_every_pass_with_no_main_board);
    RUN_TEST(test_m999_from_idle_restarts_a_latched_toolhead);
    RUN_TEST(test_a_restarted_toolhead_passes_the_handshake_again_under_a_main_board_in_idle);
    RUN_TEST(test_the_main_board_tells_a_latched_toolhead_from_a_ready_one);
    RUN_TEST(test_a_main_board_that_restarts_finds_the_toolhead_latched);
    RUN_TEST(test_m999_is_rejected_out_of_idle_and_sends_nothing);
    RUN_TEST(test_m999_that_cannot_be_sent_is_answered_with_an_error);
    RUN_TEST(test_motion_holds_the_flash_lock_from_the_start_to_the_stop_of_the_stream);
    RUN_TEST(test_a_move_is_refused_while_a_flash_write_holds_the_lock);
    RUN_TEST(test_one_line_moves_the_three_axes);
    RUN_TEST(test_a_second_move_while_moving_joins_the_queue);
    RUN_TEST(test_a_line_while_the_ring_drains_is_put_out_too);
    RUN_TEST(test_a_full_queue_holds_a_line_and_takes_it_later);
    RUN_TEST(test_an_estop_before_the_stream_starts_leaves_it_stopped);
    RUN_TEST(test_a_speed_over_the_axis_limit_is_limited);
    RUN_TEST(test_a_motion_task_that_falls_behind_is_an_estop);
    RUN_TEST(test_a_hung_planner_stops_the_output_in_twenty_milliseconds);
    RUN_TEST(test_a_planner_that_runs_is_never_taken_for_hung);
    RUN_TEST(test_the_console_estop_stops_both_boards_during_a_move);
    RUN_TEST(test_a_toolhead_estop_stops_the_main_board_without_an_echo);
    RUN_TEST(test_nothing_starts_in_estop);
    RUN_TEST(test_the_estop_frame_is_delivered_after_a_bus_off);
    RUN_TEST(test_the_estop_frame_waits_for_a_recovery_that_takes_time);
    RUN_TEST(test_a_main_estop_frame_lost_in_a_bus_off_is_sent_again);
    RUN_TEST(test_a_toolhead_estop_frame_lost_in_a_bus_off_is_sent_again);
    RUN_TEST(test_the_toolhead_link_drops_after_300_ms_of_silence_and_returns_with_sync);
    RUN_TEST(test_only_a_latched_estop_leaves_by_the_reset_command);
    RUN_TEST(test_the_watchdogs_expire_without_polling_and_not_with_it);
    RUN_TEST(test_nothing_allocates_after_initialisation);
    RUN_TEST(test_pause_and_resume_are_rejected_at_rest);
    RUN_TEST(test_a_paused_move_holds_with_the_drivers_on_and_resumes);
    RUN_TEST(test_a_pause_right_behind_the_move_holds_it_whole);
    RUN_TEST(test_the_estop_stops_a_paused_board);
    RUN_TEST(test_a_move_of_an_axis_that_is_not_homed_is_refused);
    RUN_TEST(test_a_move_starts_from_the_declared_position);
    RUN_TEST(test_a_position_outside_the_travel_is_not_declared);
    RUN_TEST(test_a_position_is_declared_only_at_rest);
    RUN_TEST(test_an_estop_loses_the_marks);
    RUN_TEST(test_a_lost_driver_refuses_the_move_and_drops_the_marks);
    RUN_TEST(test_a_driver_lost_at_rest_is_disabled_and_reported_once);
    RUN_TEST(test_m998_and_a_move_enable_a_lost_driver_again);
    RUN_TEST(test_a_failed_configuration_leaves_the_drivers_disabled);
    RUN_TEST(test_noise_at_rest_is_not_a_lost_driver);
    RUN_TEST(test_g28_is_refused_until_a_lost_driver_is_set_up_again);
    RUN_TEST(test_m998_configures_a_driver_that_lost_power);
    RUN_TEST(test_m998_marks_nothing_while_a_driver_is_silent);
    RUN_TEST(test_a_driver_lost_during_a_move_is_reported_at_its_end);
    RUN_TEST(test_a_paused_move_is_dropped_when_a_driver_was_lost);
    RUN_TEST(test_a_driver_lost_inside_a_move_stops_it);
    RUN_TEST(test_a_move_dropped_for_a_lost_driver_says_only_the_driver);
    RUN_TEST(test_a_held_move_is_dropped_when_a_driver_is_lost);
    RUN_TEST(test_g28_homes_an_axis_to_within_a_step_of_its_switch);
    RUN_TEST(test_a_switch_that_fires_before_the_start_puts_no_stream_out);
    RUN_TEST(test_a_trigger_between_the_reads_of_the_state_task_is_no_estop);
    RUN_TEST(test_a_trigger_during_the_start_is_no_estop);
    RUN_TEST(test_g28_alone_homes_the_three_axes_from_wherever_they_are);
    RUN_TEST(test_a_move_after_homing_is_true_to_a_step);
    RUN_TEST(test_ten_homings_from_different_places_agree_within_a_step);
    RUN_TEST(test_a_switch_pressed_at_the_start_is_backed_off_and_homed);
    RUN_TEST(test_a_switch_that_is_not_found_fails_the_homing);
    RUN_TEST(test_an_axis_that_fails_leaves_the_ones_before_it_homed);
    RUN_TEST(test_an_estop_during_homing_drops_the_marks);
    RUN_TEST(test_g28_is_refused_without_switches_and_waits_for_a_move);
    RUN_TEST(test_nothing_joins_or_pauses_a_homing);
    RUN_TEST(test_a_line_too_long_for_the_planner_is_refused_and_the_board_stays_idle);
    RUN_TEST(test_a_remote_stop_that_cancels_the_start_is_not_sent_back);
    RUN_TEST(test_a_stop_that_lands_before_the_start_does_not_enable_the_drivers);
    RUN_TEST(test_two_failed_reads_are_noise_and_three_are_a_lost_driver);
    RUN_TEST(test_an_estop_during_a_read_is_not_turned_into_idle);
    RUN_TEST(test_m400_is_answered_when_the_moves_have_ended);
    RUN_TEST(test_g4_is_answered_after_its_time_at_rest);
    RUN_TEST(test_m112_and_m25_act_while_a_line_is_held);
    RUN_TEST(test_an_extrusion_file_puts_out_the_filament_it_asks_for);
    RUN_TEST(test_a_retraction_before_homing_moves_only_e);
    RUN_TEST(test_a_retraction_after_a_failed_homing_moves_no_axis);
    RUN_TEST(test_a_mesh_takes_the_motor_under_zero_and_the_travel_still_holds);
    RUN_TEST(test_a_homing_of_x_keeps_z_with_a_mesh);
    RUN_TEST(test_a_declared_z_is_the_one_asked_for_with_a_mesh);
    RUN_TEST(test_a_pause_with_a_mesh_ends_on_the_surface_and_takes_no_other_mesh);
    RUN_TEST(test_a_cancelled_job_keeps_the_z_asked_for_with_a_mesh);
    RUN_TEST(test_a_z_offset_moves_the_motor_at_rest_and_not_the_z_told);
    RUN_TEST(test_a_z_offset_is_refused_past_its_limit_and_not_homed);
    RUN_TEST(test_a_z_offset_does_not_move_with_only_z_homed);
    RUN_TEST(test_a_z_offset_of_an_operator_passes_the_queued_lines_of_a_job);
    RUN_TEST(test_a_z_offset_of_a_file_keeps_its_place);
    RUN_TEST(test_a_z_offset_is_saved_when_asked_for_and_is_back_after_a_reset);
    RUN_TEST(test_a_mesh_probed_by_hand_is_in_use_after_its_last_point);
    RUN_TEST(test_a_mesh_is_saved_with_the_heaters_on_and_is_back_after_a_reset);
    RUN_TEST(test_a_mesh_is_not_saved_in_a_move_and_a_failed_write_keeps_the_stored_one);
    RUN_TEST(test_a_mesh_is_cleared_loaded_and_removed);
    RUN_TEST(test_a_spoiled_copy_of_the_mesh_is_not_used);
    RUN_TEST(test_testz_is_held_to_the_range_and_to_small_steps_near_the_bed);
    RUN_TEST(test_the_signs_of_testz_halve_the_way_to_the_nearest_height);
    RUN_TEST(test_a_way_up_passes_the_height_and_comes_back);
    RUN_TEST(test_abort_lifts_and_keeps_the_mesh_in_use);
    RUN_TEST(test_a_probing_starts_only_homed_and_at_rest_and_its_lines_only_in_it);
    RUN_TEST(test_a_probing_takes_no_other_motion_and_keeps_the_flash_locked_at_rest);
    RUN_TEST(test_a_driver_lost_at_rest_ends_the_probing);
    RUN_TEST(test_a_toolhead_lost_at_rest_leaves_abort_as_the_way_out);
    RUN_TEST(test_a_toolhead_lost_in_a_move_of_the_probing_is_a_stop);
    RUN_TEST(test_an_estop_ends_the_probing);
    RUN_TEST(test_an_accept_typed_during_the_move_is_kept_for_its_end);
    RUN_TEST(test_e_past_the_longest_line_is_refused_on_a_move_of_the_axes_too);
    RUN_TEST(test_an_estop_drops_the_e_not_yet_taken);
    RUN_TEST(test_a_held_line_extrudes_once);
    RUN_TEST(test_a_refused_line_leaves_e_where_it_was);
    RUN_TEST(test_g92_e0_and_the_modes_keep_the_total_exact);
    RUN_TEST(test_the_flow_factor_scales_the_extrusion);
    RUN_TEST(test_an_e_move_longer_than_a_line_is_refused);
    RUN_TEST(test_many_absolute_extrusions_add_up_to_the_last_e);
    RUN_TEST(test_a_stop_inside_a_pass_answers_the_held_line_as_a_stop);
    RUN_TEST(test_the_modes_and_the_offset_move_the_machine_to_the_right_place);
    RUN_TEST(test_ignored_and_report_lines_are_answered);
    RUN_TEST(test_m84_turns_the_drivers_off_after_the_moves_and_drops_the_marks);
    RUN_TEST(test_the_job_limits_apply_from_their_line_on_and_report_the_ceiling);
    RUN_TEST(test_m400_is_not_ok_on_a_stopped_board);
    RUN_TEST(test_m24_that_finds_a_lost_driver_answers_the_held_line_too);
    RUN_TEST(test_a_pressure_advance_over_the_ceiling_is_limited_and_reported);
    RUN_TEST(test_an_extrusion_with_an_advance_reaches_the_toolhead_on_its_count);
    RUN_TEST(test_an_acceleration_under_the_floor_is_reported);
    RUN_TEST(test_a_silent_toolhead_is_lost_at_300_ms_and_found_again);
    RUN_TEST(test_a_late_main_board_reads_the_answer_before_the_limit);
    RUN_TEST(test_the_hello_of_another_build_does_not_keep_the_link);
    RUN_TEST(test_the_loss_is_not_said_after_an_estop);
    RUN_TEST(test_the_frames_the_toolhead_drops_are_said_at_most_once_a_second);
    RUN_TEST(test_a_report_the_controller_refuses_is_sent_later);
    RUN_TEST(test_a_move_and_a_homing_are_refused_with_the_link_down);
    RUN_TEST(test_a_move_read_in_the_pass_that_loses_the_link_is_refused);
    RUN_TEST(test_a_move_and_a_homing_are_refused_with_the_toolhead_stopped);
    RUN_TEST(test_the_ways_out_are_not_refused_with_an_unavailable_toolhead);
    RUN_TEST(test_a_lost_link_stops_a_move);
    RUN_TEST(test_a_lost_link_stops_a_paused_move);
    RUN_TEST(test_a_lost_link_stops_a_homing);
    RUN_TEST(test_a_toolhead_that_reports_a_stop_stops_a_move_with_no_frame_back);
    RUN_TEST(test_update_toolhead_leaves_a_version_mismatch);
    RUN_TEST(test_update_toolhead_in_idle_sends_no_periodic_frame_and_takes_no_move);
    RUN_TEST(test_update_toolhead_in_init_with_the_toolhead_in_its_bootloader);
    RUN_TEST(test_update_toolhead_is_refused_with_a_move_a_latch_or_no_image);
    RUN_TEST(test_update_toolhead_stopped_by_m112_does_not_reset_the_main_board);
    RUN_TEST(test_update_toolhead_that_fails_says_why_and_can_be_typed_again);
    RUN_TEST(test_a_short_segment_file_puts_out_exactly_its_steps);
    RUN_TEST(test_wires_cut_at_rest_drop_the_link_and_it_returns_alone);
    RUN_TEST(test_wires_cut_during_a_move_stop_both_boards_once_back);
    RUN_TEST(test_a_stop_with_a_full_queue_reaches_the_toolhead_once_the_wires_are_back);
    RUN_TEST(test_a_circle_file_returns_to_where_it_started_and_puts_out_its_steps);
    RUN_TEST(test_a_sliced_file_runs_to_its_end_and_puts_out_its_steps);
    RUN_TEST(test_the_toolhead_reports_the_temperature_and_the_report_goes_stale);
    RUN_TEST(test_the_reported_temperature_is_the_mean_of_the_readings);
    RUN_TEST(test_a_bed_target_drives_the_gate);
    RUN_TEST(test_an_estop_turns_the_bed_off);
    RUN_TEST(test_a_bed_sensor_fault_is_an_estop);
    RUN_TEST(test_a_silent_toolhead_clears_the_bed_target);
    RUN_TEST(test_a_heating_bed_holds_off_flash_writes);
    RUN_TEST(test_m104_sets_the_target_and_m105_reports_it);
    RUN_TEST(test_m140_sets_the_bed_target_and_m105_reports_it);
    RUN_TEST(test_m190_holds_the_line_until_the_temperature);
    RUN_TEST(test_turn_off_heaters_ends_an_m190);
    RUN_TEST(test_m109_holds_the_line_until_the_temperature);
    RUN_TEST(test_the_wait_of_m109_ends_with_the_target_or_a_stop);
    RUN_TEST(test_the_cooldown_cancels_an_m109_that_still_waits_for_the_moves);
    RUN_TEST(test_m109_does_not_wait_for_a_target_under_the_floor);
    RUN_TEST(test_the_cooldown_and_the_report_pass_any_line_that_waits);
    RUN_TEST(test_a_lost_driver_during_m109_clears_the_target);
    RUN_TEST(test_an_open_hotend_sensor_stops_both_boards);
    RUN_TEST(test_noise_on_the_hotend_sensor_is_not_a_fault);
    RUN_TEST(test_a_failed_read_of_the_hotend_is_a_sensor_fault);
    RUN_TEST(test_an_over_temperature_stops_both_boards);
    RUN_TEST(test_a_hotend_that_does_not_warm_stops_both_boards);
    RUN_TEST(test_the_fan_of_a_job_is_told_to_the_toolhead);
    RUN_TEST(test_a_stop_says_no_fan);
    RUN_TEST(test_the_board_tells_the_fan_and_the_factors);
    RUN_TEST(test_the_part_cooler_is_kicked_at_a_start_from_rest_only);
    RUN_TEST(test_a_lost_link_and_a_stop_turn_the_part_cooler_off);
    RUN_TEST(test_the_hotend_fan_follows_the_temperature_with_no_main_board);
    RUN_TEST(test_the_hotend_fan_runs_latched_and_without_a_reading);
    RUN_TEST(test_the_heater_takes_the_duty_of_the_pid);
    RUN_TEST(test_the_toolhead_tunes_the_hotend_by_the_relay);
    RUN_TEST(test_pid_calibrate_of_the_bed_answers_with_the_gains);
    RUN_TEST(test_pid_calibrate_of_the_hotend_answers_with_the_gains);
    RUN_TEST(test_pid_calibrate_is_refused);
    RUN_TEST(test_a_calibration_ends_with_turn_off_heaters_and_with_a_stop);
    RUN_TEST(test_a_toolhead_that_restarts_ends_a_calibration);
    RUN_TEST(test_a_calibration_that_does_not_end_times_out);
    RUN_TEST(test_a_calibration_right_after_another_runs_its_own_relay);
    RUN_TEST(test_save_config_that_cannot_verify_leaves_no_new_copy);
    RUN_TEST(test_save_config_of_a_mesh_and_gains_on_a_hot_machine_writes_the_mesh_alone);
    RUN_TEST(test_a_lost_driver_ends_a_calibration_and_says_so);
    RUN_TEST(test_save_config_writes_the_gains_to_the_other_copy_and_resets);
    RUN_TEST(test_save_config_is_refused_and_a_failed_write_keeps_the_copy);
    RUN_TEST(test_a_calibration_needs_a_zero_first_and_ends_with_a_stop);
    RUN_TEST(test_a_target_needs_a_zero_first_and_stays_under_the_limit);
    RUN_TEST(test_the_target_of_the_main_board_heats_the_toolhead);
    RUN_TEST(test_a_target_is_refused_over_the_limit_or_without_a_toolhead);
    RUN_TEST(test_a_target_is_refused_until_the_toolhead_is_synced);
    RUN_TEST(test_a_stop_of_either_board_clears_the_target);
    RUN_TEST(test_a_toolhead_restarted_under_a_target_stays_off_and_the_target_is_cleared);
    RUN_TEST(test_every_stop_turns_the_heater_off);
    RUN_TEST(test_a_lost_link_cuts_the_heater);
    RUN_TEST(test_no_heat_before_the_handshake_or_in_error);
    RUN_TEST(test_a_job_runs_its_file_to_the_end_with_every_step);
    RUN_TEST(test_the_board_tells_the_modes_of_the_job_or_of_the_web);
    RUN_TEST(test_a_job_tells_its_file_bytes_and_time);
    RUN_TEST(test_the_print_time_of_a_job_excludes_its_pauses);
    RUN_TEST(test_a_failed_job_keeps_its_message);
    RUN_TEST(test_the_last_job_is_cleared_and_a_job_under_way_is_not);
    RUN_TEST(test_the_web_starts_a_file_by_its_path);
    RUN_TEST(test_a_job_starts_from_idle_alone);
    RUN_TEST(test_an_unknown_command_is_said_and_the_job_goes_on);
    RUN_TEST(test_a_pause_of_the_file_is_taken_after_the_moves_before_it);
    RUN_TEST(test_a_pause_in_the_last_line_holds_the_job);
    RUN_TEST(test_a_command_that_cannot_be_skipped_ends_the_job);
    RUN_TEST(test_a_refused_line_ends_the_job_and_the_heat);
    RUN_TEST(test_a_card_that_fails_or_a_line_too_long_ends_the_job);
    RUN_TEST(test_an_estop_ends_the_job_as_an_error);
    RUN_TEST(test_a_paused_job_resumes_with_every_step);
    RUN_TEST(test_a_job_paused_in_a_wait_takes_no_line_until_it_resumes);
    RUN_TEST(test_a_cancelled_job_stops_where_it_says_it_is);
    RUN_TEST(test_a_paused_job_is_cancelled);
    RUN_TEST(test_an_operator_tunes_a_job_and_moves_nothing);
    RUN_TEST(test_a_job_homes_and_turns_the_motors_off);
    RUN_TEST(test_the_operator_target_replaces_the_one_a_job_waits_for);
    RUN_TEST(test_a_file_does_not_rewrite_the_board_that_reads_it);
    RUN_TEST(test_nothing_of_a_file_runs_after_its_own_cancel);
    RUN_TEST(test_a_cancel_does_not_wait_for_a_homing);
    RUN_TEST(test_heaters_off_reaches_a_target_that_waits);
    RUN_TEST(test_a_job_that_loses_its_heaters_ends);
    RUN_TEST(test_a_long_line_that_is_ignored_does_not_end_the_job);
    RUN_TEST(test_a_move_ended_while_its_queue_is_being_dropped_ends_the_job);
    return UNITY_END();
}
