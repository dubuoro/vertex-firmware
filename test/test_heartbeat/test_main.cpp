// Host test of the heartbeat watch (#26): one context counts its passes, another asks whether the
// count has stopped for longer than a limit.
#include <unity.h>

#include "vertex/core/Heartbeat.hpp"

using namespace vertex;
using core::HeartbeatWatch;
using core::Tick;
using core::Ticks;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint32_t TICKS_PER_MS = 2000; // 0.5 us
constexpr Ticks LIMIT(20 * TICKS_PER_MS);

Tick ms(uint64_t n)
{
    return Tick(n * TICKS_PER_MS);
}

} // namespace

void test_a_count_that_moves_is_never_stale()
{
    HeartbeatWatch watch(LIMIT);
    watch.rearm(ms(0), 0);
    for (uint32_t i = 1; i <= 100; ++i) {
        TEST_ASSERT_FALSE(watch.stale(ms(i * 10), i));
    }
}

void test_a_count_stopped_for_the_limit_is_stale_and_not_before()
{
    HeartbeatWatch watch(LIMIT);
    watch.rearm(ms(0), 5);
    TEST_ASSERT_FALSE(watch.stale(ms(19), 5));
    TEST_ASSERT_FALSE(watch.stale(Tick(20 * TICKS_PER_MS - 1), 5));
    TEST_ASSERT_TRUE(watch.stale(ms(20), 5));
    TEST_ASSERT_TRUE(watch.stale(ms(500), 5));
}

void test_a_move_of_the_count_restarts_the_wait()
{
    HeartbeatWatch watch(LIMIT);
    watch.rearm(ms(0), 1);
    TEST_ASSERT_FALSE(watch.stale(ms(15), 1));
    TEST_ASSERT_FALSE(watch.stale(ms(16), 2)); // moved at 16
    TEST_ASSERT_FALSE(watch.stale(ms(35), 2)); // 19 ms since it moved
    TEST_ASSERT_TRUE(watch.stale(ms(36), 2));
}

void test_rearm_forgets_the_time_the_count_was_stopped()
{
    HeartbeatWatch watch(LIMIT);
    watch.rearm(ms(0), 7);
    TEST_ASSERT_TRUE(watch.stale(ms(100), 7));
    watch.rearm(ms(100), 7);
    TEST_ASSERT_FALSE(watch.stale(ms(110), 7));
    TEST_ASSERT_TRUE(watch.stale(ms(120), 7));
}

void test_the_count_wrapping_is_a_move()
{
    HeartbeatWatch watch(LIMIT);
    watch.rearm(ms(0), 0xFFFFFFFFU);
    TEST_ASSERT_FALSE(watch.stale(ms(10), 0));
}

void test_the_longest_gap_between_moves_is_kept()
{
    HeartbeatWatch watch(LIMIT);
    watch.rearm(ms(0), 0);
    (void)watch.stale(ms(3), 1);
    (void)watch.stale(ms(12), 2); // 9 ms since the last move
    (void)watch.stale(ms(14), 3);
    TEST_ASSERT_EQUAL_UINT32(9 * TICKS_PER_MS, watch.longest().count());
    watch.clearLongest();
    TEST_ASSERT_EQUAL_UINT32(0, watch.longest().count());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_count_that_moves_is_never_stale);
    RUN_TEST(test_a_count_stopped_for_the_limit_is_stale_and_not_before);
    RUN_TEST(test_a_move_of_the_count_restarts_the_wait);
    RUN_TEST(test_rearm_forgets_the_time_the_count_was_stopped);
    RUN_TEST(test_the_count_wrapping_is_a_move);
    RUN_TEST(test_the_longest_gap_between_moves_is_kept);
    return UNITY_END();
}
