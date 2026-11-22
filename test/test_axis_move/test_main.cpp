// Host test of the skeleton's single-axis generator (motion/AxisMove.hpp, #30).
#include <array>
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

} // namespace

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
    return UNITY_END();
}
