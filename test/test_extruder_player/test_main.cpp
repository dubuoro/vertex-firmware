// The player of the extruder stream on the toolhead (extrusion §2, §4), against a fake step timer.
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/toolhead/ExtruderPlayer.hpp"

using namespace vertex;
using proto::StreamStop;

namespace
{

constexpr uint32_t NOW = 90'000;
constexpr uint32_t DEADLINE = toolhead::ExtruderPlayer::DEADLINE;

struct Rig
{
    host::FakeStepTimer timer;
    core::EstopLatch latch;
    toolhead::ExtruderPlayer player{timer, latch};
    proto::ClockEstimator map; // of two equal clocks
    uint32_t now = NOW;

    explicit Rig(bool locked = true)
    {
        player.driverReady(true);
        for (uint32_t i = 0; locked && i < 16; ++i) {
            map.add(core::Tick(1'000 + i * 4'000), 1'000 + i * 4'000);
        }
    }
    // Received now and handled `late` ticks after.
    void take(hal::CanFrame f, uint32_t late = 0)
    {
        f.rx_tick = now;
        player.frame(f, map, core::Tick(now + late));
    }
    void anchor(uint32_t tick, bool end = false) { take(proto::makeStepAnchor(tick, end)); }
    void segment(uint16_t count, bool reverse = false, uint32_t interval = 100)
    {
        take(proto::makeStepSegment({interval << 12U, 0, count, reverse}));
    }
    void run(uint32_t to) { timer.runUntil(to); }
    bool owes(StreamStop reason) const
    {
        StreamStop got{};
        return player.owed(got) && got == reason;
    }
    bool owesNothing() const
    {
        StreamStop got{};
        return !player.owed(got);
    }
};

void test_a_stream_with_no_driver_set_up_stops_with_no_step()
{
    Rig rig;
    rig.player.driverReady(false);
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(10);
    rig.run(120'000);
    TEST_ASSERT_EQUAL_size_t(0, rig.timer.made.size());
    TEST_ASSERT_TRUE(rig.owes(StreamStop::NoDriver));
}

// The report of a loss that waits for room on the bus is not replaced by what follows from it.
void test_a_lost_driver_stays_the_reason_owed()
{
    Rig rig;
    rig.player.driverLost();
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    TEST_ASSERT_TRUE(rig.owes(StreamStop::DriverLost));
}

void test_the_steps_are_those_of_the_segments()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(10);
    rig.run(120'000);
    TEST_ASSERT_EQUAL_size_t(10, rig.timer.made.size());
    for (uint32_t i = 0; i < 10; ++i) {
        TEST_ASSERT_EQUAL_UINT32(100'100 + 100 * i, rig.timer.made[i].tick);
        TEST_ASSERT_FALSE(rig.timer.made[i].reverse);
    }
}

void test_a_reversal_changes_direction_at_its_first_step()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(3);
    rig.anchor(101'000);
    rig.segment(2, true);
    rig.run(120'000);
    TEST_ASSERT_EQUAL_size_t(5, rig.timer.made.size());
    TEST_ASSERT_FALSE(rig.timer.made[2].reverse);
    TEST_ASSERT_TRUE(rig.timer.made[3].reverse);
    TEST_ASSERT_EQUAL_UINT32(101'100, rig.timer.made[3].tick);
}

void test_a_resume_of_a_running_stream_keeps_the_queue()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(10);
    rig.take(proto::makeResume());
    rig.anchor(102'000);
    rig.segment(10);
    rig.run(120'000);
    TEST_ASSERT_EQUAL_size_t(20, rig.timer.made.size());
}

void test_nothing_is_taken_before_a_resume()
{
    Rig rig;
    rig.anchor(100'000);
    rig.segment(10);
    rig.run(120'000);
    TEST_ASSERT_EQUAL_size_t(0, rig.timer.made.size());
    TEST_ASSERT_TRUE(rig.owesNothing());
}

void test_silence_stops_at_the_deadline()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(100, false, 1'000);
    rig.run(NOW + DEADLINE + 50'000);
    TEST_ASSERT_TRUE(rig.timer.made.back().tick <= NOW + DEADLINE);
    const size_t made = rig.timer.made.size();
    TEST_ASSERT_TRUE(rig.owes(StreamStop::Deadline));
    rig.player.reported();
    TEST_ASSERT_TRUE(rig.owesNothing());
    rig.now = 200'000;
    rig.anchor(201'000);
    rig.segment(10);
    rig.run(230'000);
    TEST_ASSERT_EQUAL_size_t(made, rig.timer.made.size());
    rig.take(proto::makeResume());
    rig.anchor(201'000);
    rig.segment(10);
    rig.run(230'000);
    TEST_ASSERT_EQUAL_size_t(made + 10, rig.timer.made.size()); // nothing of the old queue
}

void test_a_frame_handled_after_its_deadline_stops_at_once()
{
    Rig rig;
    rig.take(proto::makeResume(), DEADLINE + 1);
    TEST_ASSERT_TRUE(rig.owes(StreamStop::Deadline));
}

void test_a_heartbeat_moves_the_deadline()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(100, false, 1'000); // to 200,000
    for (uint32_t i = 0; i < 12; ++i) {
        rig.now += 10'000;
        rig.run(rig.now);
        rig.take(proto::makeStepBeat());
    }
    rig.run(rig.now + 1'000);
    TEST_ASSERT_EQUAL_size_t(100, rig.timer.made.size());
    TEST_ASSERT_TRUE(rig.owesNothing());
}

void test_the_end_of_a_run_takes_the_deadline_off()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.segment(100, false, 1'000);
    rig.anchor(200'000, true);
    rig.run(400'000);
    TEST_ASSERT_EQUAL_size_t(100, rig.timer.made.size());
    TEST_ASSERT_TRUE(rig.owesNothing());
}

void test_a_step_late_by_more_than_100_us_stops()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(NOW - 100 - 200); // first step 200 ticks in the past
    rig.segment(1);
    rig.run(NOW);
    TEST_ASSERT_EQUAL_size_t(1, rig.timer.made.size());
    rig.anchor(NOW - 100 - 201);
    rig.segment(1);
    rig.run(NOW);
    TEST_ASSERT_EQUAL_size_t(1, rig.timer.made.size());
    TEST_ASSERT_TRUE(rig.owes(StreamStop::LateStep));
}

void test_the_queue_holds_32()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000); // taken at once by the arming
    rig.segment(1);      // taken at once: its step is armed
    for (uint32_t i = 0; i < 32; ++i) {
        rig.segment(1);
    }
    TEST_ASSERT_TRUE(rig.owesNothing());
    rig.segment(1);
    TEST_ASSERT_TRUE(rig.owes(StreamStop::QueueFull));
}

void test_the_queue_stats_hold_the_depth_and_count_a_run_dry()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    for (int i = 0; i < 5; ++i) {
        rig.segment(2);
    }
    TEST_ASSERT_EQUAL_UINT32(4, rig.player.queueStats().max);
    TEST_ASSERT_EQUAL_UINT32(1, rig.player.queueStats().dry); // the start of the run, once
    rig.anchor(101'000);                                      // a re-anchor mid run does not count
    rig.segment(2, true);
    TEST_ASSERT_EQUAL_UINT32(1, rig.player.queueStats().dry);
    rig.run(120'000);
    rig.segment(2);
    TEST_ASSERT_EQUAL_UINT32(2, rig.player.queueStats().dry);
}

void test_an_anchor_without_a_locked_map_stops()
{
    Rig rig(false);
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    TEST_ASSERT_TRUE(rig.owes(StreamStop::MapNotLocked));
}

void test_a_halt_or_a_latch_stops_with_no_report()
{
    Rig halted;
    halted.take(proto::makeResume());
    halted.anchor(100'000);
    halted.segment(10);
    halted.player.halt();
    halted.run(400'000);
    TEST_ASSERT_EQUAL_size_t(0, halted.timer.made.size());
    TEST_ASSERT_TRUE(halted.owesNothing());

    Rig latched;
    latched.take(proto::makeResume());
    latched.anchor(100'000);
    latched.segment(10);
    latched.latch.trip(core::EstopReason::Remote);
    latched.run(120'000);
    TEST_ASSERT_EQUAL_size_t(1, latched.timer.made.size()); // the one already armed
    TEST_ASSERT_TRUE(latched.owesNothing());
}

void test_a_deadline_before_the_arming_leaves_no_step()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(100'000);
    rig.timer.during_step = [&rig] { rig.player.deadline(); };
    rig.segment(10);
    rig.run(400'000);
    TEST_ASSERT_EQUAL_size_t(0, rig.timer.made.size());
}

// The deadline lands between the choice of the step and its arming, and the step is already due.
void test_a_stop_before_the_arming_lets_no_due_step_pulse()
{
    Rig rig;
    rig.take(proto::makeResume());
    rig.anchor(NOW - 100);
    rig.timer.during_step = [&rig] { rig.player.deadline(); };
    rig.timer.after_step = [&rig] { rig.run(NOW); }; // the compare fires at once
    rig.segment(10);
    TEST_ASSERT_EQUAL_size_t(0, rig.timer.made.size());
}

} // namespace

void setUp() {}
void tearDown() {}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_stream_with_no_driver_set_up_stops_with_no_step);
    RUN_TEST(test_a_lost_driver_stays_the_reason_owed);
    RUN_TEST(test_the_steps_are_those_of_the_segments);
    RUN_TEST(test_a_reversal_changes_direction_at_its_first_step);
    RUN_TEST(test_a_resume_of_a_running_stream_keeps_the_queue);
    RUN_TEST(test_nothing_is_taken_before_a_resume);
    RUN_TEST(test_silence_stops_at_the_deadline);
    RUN_TEST(test_a_frame_handled_after_its_deadline_stops_at_once);
    RUN_TEST(test_a_heartbeat_moves_the_deadline);
    RUN_TEST(test_the_end_of_a_run_takes_the_deadline_off);
    RUN_TEST(test_a_step_late_by_more_than_100_us_stops);
    RUN_TEST(test_the_queue_holds_32);
    RUN_TEST(test_the_queue_stats_hold_the_depth_and_count_a_run_dry);
    RUN_TEST(test_an_anchor_without_a_locked_map_stops);
    RUN_TEST(test_a_halt_or_a_latch_stops_with_no_report);
    RUN_TEST(test_a_deadline_before_the_arming_leaves_no_step);
    RUN_TEST(test_a_stop_before_the_arming_lets_no_due_step_pulse);
    return UNITY_END();
}
