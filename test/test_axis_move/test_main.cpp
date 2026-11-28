// Host test of the skeleton's single-axis generator (motion/AxisMove.hpp, #30).
#include <array>
#include <cmath>
#include <unity.h>

#include "vertex/motion/AxisMove.hpp"

using namespace vertex;
using core::Status;
using motion::AxisMove;

void setUp() {}
void tearDown() {}

namespace
{

struct Capture
{
    uint32_t edges = 0;
    uint32_t longest_pulse = 0;
    uint32_t shortest_gap = 0xFFFF'FFFFU;
    uint32_t buffers = 0;
    uint8_t dir_seen = 0;
};

// Runs the generator through its buffers until the move has left the ring.
Capture run(AxisMove& move, uint8_t axis)
{
    Capture c;
    std::array<uint8_t, hal::STEP_BUFFER_BYTES> buffer{};
    const uint8_t step = motion::stepLane(axis);
    bool high = false;
    uint32_t pulse = 0;
    uint32_t gap = 0xFFFF'FFFFU;
    for (uint32_t n = 0; n < 4'000'000 && move.idleBuffers() < hal::STEP_BUFFER_COUNT; ++n) {
        move.fill(buffer.data());
        ++c.buffers;
        for (const uint8_t byte : buffer) {
            c.dir_seen = static_cast<uint8_t>(c.dir_seen | (byte & motion::dirLane(axis)));
            const bool now = (byte & step) != 0;
            if (now && !high) {
                ++c.edges;
                if (gap != 0xFFFF'FFFFU && gap < c.shortest_gap) {
                    c.shortest_gap = gap;
                }
                pulse = 0;
            }
            if (now) {
                ++pulse;
                if (pulse > c.longest_pulse) {
                    c.longest_pulse = pulse;
                }
                gap = 0;
            } else if (gap != 0xFFFF'FFFFU) {
                ++gap;
            }
            high = now;
        }
    }
    return c;
}

// The step time of the trapezoid in float, as a reference: it holds a tick for moves of a few
// seconds.
uint32_t referenceTick(uint32_t index, float distance, float spm, float speed, float accel)
{
    const float total = std::floor(distance * spm + 0.5F) / spm;
    float ramp = speed * speed / (2.0F * accel);
    float peak = speed;
    if (2.0F * ramp >= total) {
        ramp = total / 2.0F;
        peak = std::sqrt(accel * total);
    }
    const float cruise = total - 2.0F * ramp;
    const float duration = 2.0F * (peak / accel) + cruise / peak;
    const float s = static_cast<float>(index + 1U) / spm;
    float t = 0.0F;
    if (s <= ramp) {
        t = std::sqrt(2.0F * s / accel);
    } else if (s <= ramp + cruise) {
        t = peak / accel + (s - ramp) / peak;
    } else {
        t = duration - std::sqrt(2.0F * std::fmax(total - s, 0.0F) / accel);
    }
    return static_cast<uint32_t>(t * motion::TICKS_PER_SECOND + 0.5F);
}

// Every rising edge of the move against the reference.
void checkStepTimes(float distance, float spm, float speed, float accel)
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, distance, true, spm, speed, accel));
    std::array<uint8_t, hal::STEP_BUFFER_BYTES> buffer{};
    uint32_t tick = 0;
    uint32_t edges = 0;
    bool high = false;
    while (move.idleBuffers() < hal::STEP_BUFFER_COUNT) {
        move.fill(buffer.data());
        for (const uint8_t byte : buffer) {
            const bool now = (byte & motion::stepLane(0)) != 0;
            if (now && !high) {
                TEST_ASSERT_UINT32_WITHIN(3, referenceTick(edges, distance, spm, speed, accel),
                                          tick);
                ++edges;
            }
            high = now;
            ++tick;
        }
    }
    TEST_ASSERT_EQUAL_UINT32(move.totalSteps(), edges);
}

} // namespace

void test_the_step_times_follow_the_trapezoid()
{
    checkStepTimes(100.0F, 80.0F, 50.0F, 3000.0F);   // long cruise
    checkStepTimes(0.5F, 80.0F, 200.0F, 3000.0F);    // triangular
    checkStepTimes(60.0F, 133.0F, 300.0F, 20000.0F); // at the rate limit
    checkStepTimes(5.0F, 400.0F, 40.0F, 100.0F);     // slow ramp
    checkStepTimes(0.0125F, 80.0F, 10.0F, 100.0F);   // one step
    checkStepTimes(0.0375F, 80.0F, 10.0F, 100.0F);   // three steps
    checkStepTimes(2.0F, 80.0F, 20.0F, 1000000.0F);  // a ramp shorter than a step
}

void test_a_long_cruise_joins_the_ramps_without_losing_or_crowding_steps()
{
    AxisMove move;
    // 150 s at 8,000 steps/s: far past what a float of ticks holds.
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 15000.0F, true, 80.0F, 100.0F, 1000.0F));
    const Capture c = run(move, 0);
    TEST_ASSERT_EQUAL_UINT32(1'200'000, c.edges);
    TEST_ASSERT_UINT32_WITHIN(3, 250 - motion::STEP_PULSE_TICKS, c.shortest_gap);
}

void test_a_ramp_just_under_a_step_does_not_merge_the_last_two_steps()
{
    AxisMove move;
    // The speed puts the ramp a hair under one step, where float rounding moved the end of the
    // cruise.
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 256.277F, true, 80.0F, 1.58046687F, 100.0F));
    TEST_ASSERT_EQUAL_UINT32(20502, move.totalSteps());
    TEST_ASSERT_EQUAL_UINT32(20502, run(move, 0).edges);
}

void test_a_move_too_long_for_its_tick_count_is_refused_and_changes_nothing()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 1.0F, true, 80.0F, 10.0F, 100.0F));
    // 3,000 s.
    TEST_ASSERT_EQUAL(Status::Rejected, move.plan(0, 3000.0F, true, 80.0F, 1.0F, 100.0F));
    TEST_ASSERT_EQUAL_UINT32(80, move.totalSteps());
}

void test_every_step_is_emitted_for_a_long_move()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 100.0F, true, 80.0F, 50.0F, 3000.0F));
    const Capture c = run(move, 0);
    TEST_ASSERT_EQUAL_UINT32(8000, move.totalSteps());
    TEST_ASSERT_EQUAL_UINT32(8000, c.edges);
    TEST_ASSERT_TRUE(move.finished());
}

void test_a_triangular_move_that_never_reaches_speed()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(1, 0.5F, false, 80.0F, 200.0F, 3000.0F));
    const Capture c = run(move, 1);
    TEST_ASSERT_EQUAL_UINT32(40, c.edges);
    TEST_ASSERT_EQUAL_UINT8(0, c.dir_seen); // negative direction: DIR lane stays low
}

void test_the_direction_lane_is_held_for_the_whole_move()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(2, 1.0F, true, 80.0F, 20.0F, 1000.0F));
    const Capture c = run(move, 2);
    TEST_ASSERT_EQUAL_UINT8(motion::dirLane(2), c.dir_seen);
}

void test_a_pulse_is_four_ticks_and_pulses_do_not_merge_at_the_rate_limit()
{
    AxisMove move;
    // 300 mm/s at 133 steps/mm is 39,900 steps/s, just under R.
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 60.0F, true, 133.0F, 300.0F, 20000.0F));
    const Capture c = run(move, 0);
    TEST_ASSERT_EQUAL_UINT32(motion::STEP_PULSE_TICKS, c.longest_pulse);
    TEST_ASSERT_TRUE(c.shortest_gap >= 1);
    TEST_ASSERT_EQUAL_UINT32(move.totalSteps(), c.edges);
}

void test_the_move_lasts_about_as_long_as_the_trapezoid_says()
{
    AxisMove move;
    // 100 mm at 50 mm/s with 1000 mm/s^2: 0.05 s + 1.95 s + 0.05 s... accel 0.05 s over 1.25 mm.
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 100.0F, true, 80.0F, 50.0F, 1000.0F));
    const Capture c = run(move, 0);
    const float seconds = static_cast<float>(c.buffers - hal::STEP_BUFFER_COUNT) *
                          static_cast<float>(hal::STEP_BUFFER_BYTES) / motion::TICKS_PER_SECOND;
    TEST_ASSERT_FLOAT_WITHIN(0.05F, 2.05F, seconds); // 100/50 + 50/1000
}

void test_a_speed_above_the_step_rate_limit_is_refused()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::SpeedRange, move.plan(0, 10.0F, true, 400.0F, 120.0F, 1000.0F));
}

void test_bad_arguments_are_rejected_and_a_zero_move_is_finished()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Rejected, move.plan(3, 1.0F, true, 80.0F, 10.0F, 100.0F));
    TEST_ASSERT_EQUAL(Status::Rejected, move.plan(0, -1.0F, true, 80.0F, 10.0F, 100.0F));
    TEST_ASSERT_EQUAL(Status::Rejected, move.plan(0, 1.0F, true, 0.0F, 10.0F, 100.0F));
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 0.0F, true, 80.0F, 10.0F, 100.0F));
    TEST_ASSERT_TRUE(move.finished());
}

void test_a_second_move_starts_where_the_stream_is()
{
    AxisMove move;
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 2.0F, true, 80.0F, 20.0F, 1000.0F));
    TEST_ASSERT_EQUAL_UINT32(160, run(move, 0).edges);
    TEST_ASSERT_EQUAL(Status::Ok, move.plan(0, 1.0F, false, 80.0F, 20.0F, 1000.0F));
    TEST_ASSERT_EQUAL_UINT32(80, run(move, 0).edges);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_every_step_is_emitted_for_a_long_move);
    RUN_TEST(test_a_triangular_move_that_never_reaches_speed);
    RUN_TEST(test_the_direction_lane_is_held_for_the_whole_move);
    RUN_TEST(test_a_pulse_is_four_ticks_and_pulses_do_not_merge_at_the_rate_limit);
    RUN_TEST(test_the_move_lasts_about_as_long_as_the_trapezoid_says);
    RUN_TEST(test_a_speed_above_the_step_rate_limit_is_refused);
    RUN_TEST(test_bad_arguments_are_rejected_and_a_zero_move_is_finished);
    RUN_TEST(test_a_second_move_starts_where_the_stream_is);
    RUN_TEST(test_the_step_times_follow_the_trapezoid);
    RUN_TEST(test_a_long_cruise_joins_the_ramps_without_losing_or_crowding_steps);
    RUN_TEST(test_a_move_too_long_for_its_tick_count_is_refused_and_changes_nothing);
    RUN_TEST(test_a_ramp_just_under_a_step_does_not_merge_the_last_two_steps);
    return UNITY_END();
}
