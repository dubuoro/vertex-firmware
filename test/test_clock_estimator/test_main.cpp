// Host test of the estimate of the main board clock on the toolhead (time §3, #229).
#include <cstdint>
#include <unity.h>

#include "vertex/proto/ClockEstimator.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint64_t PERIOD = 200'000; // 100 ms of SYNC
constexpr int64_t SKEW_PPM = 24;     // the main board runs fast, as measured between the crystals

// The two clocks: the main board reads `offset` at local zero and runs SKEW_PPM faster.
struct Link
{
    uint64_t local;
    uint64_t offset;
    proto::ClockEstimator estimator;

    uint64_t mainAt(uint64_t t) const { return offset + t + t * SKEW_PPM / 1'000'000; }
    void pair(int64_t error = 0)
    {
        local += PERIOD;
        estimator.add(core::Tick(local),
                      static_cast<uint32_t>(mainAt(local) + static_cast<uint64_t>(error)));
    }
    void pairs(uint32_t n)
    {
        for (uint32_t i = 0; i < n; ++i) {
            pair();
        }
    }
    // The error, in ticks, of the local time the map gives for a main time half a second ahead.
    int64_t error() const
    {
        const uint64_t at = local + 1'000'000;
        const uint32_t main_low = static_cast<uint32_t>(mainAt(at));
        const core::Tick main = estimator.extend(main_low, core::Tick(local));
        const int64_t got = static_cast<int64_t>(estimator.map().toToolhead(main).count());
        return got - static_cast<int64_t>(at);
    }
};

void assertNear(int64_t error)
{
    TEST_ASSERT_INT64_WITHIN(2, 0, error);
}

} // namespace

void test_locks_at_the_sixteenth_pair()
{
    Link link{1000, 5'000'000, {}};
    link.pairs(15);
    TEST_ASSERT_FALSE(link.estimator.locked());
    link.pairs(1);
    TEST_ASSERT_TRUE(link.estimator.locked());
}

void test_follows_a_skew_of_24_ppm()
{
    Link link{1000, 5'000'000, {}};
    link.pairs(200);
    assertNear(link.error());
}

void test_a_main_board_behind_the_toolhead_is_followed()
{
    Link link{900'000'000, 7, {}};
    link.pairs(200);
    assertNear(link.error());
}

// Pairs off by `ticks`, one way and the other, as jitter of the reception is.
void noisy(Link& link, int64_t ticks, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) {
        link.pair(i % 2 == 0 ? ticks : -ticks);
    }
}

// Locked below a mean residual of 5 us and dropped only at 20 us, so that it does not flicker.
void test_the_lock_is_kept_past_the_residual_that_grants_it()
{
    Link fresh{1000, 5'000'000, {}};
    noisy(fresh, 20, 100);
    TEST_ASSERT_FALSE(fresh.estimator.locked());

    Link link{1000, 5'000'000, {}};
    link.pairs(100);
    noisy(link, 20, 100);
    TEST_ASSERT_TRUE(link.estimator.locked());
    noisy(link, 100, 100);
    TEST_ASSERT_FALSE(link.estimator.locked());
    link.pairs(100);
    TEST_ASSERT_TRUE(link.estimator.locked());
}

void test_one_stray_pair_changes_nothing()
{
    Link link{1000, 5'000'000, {}};
    link.pairs(200);
    link.pair(2000); // 1 ms
    TEST_ASSERT_TRUE(link.estimator.locked());
    assertNear(link.error());
}

void test_a_main_board_that_restarts_is_locked_to_again()
{
    Link link{1000, 500'000'000, {}};
    link.pairs(200);
    link.offset = 0 - link.local; // its clock reads zero now
    link.pairs(8);
    TEST_ASSERT_FALSE(link.estimator.locked());
    link.pairs(200);
    TEST_ASSERT_TRUE(link.estimator.locked());
    assertNear(link.error());
}

void test_the_wraps_of_32_bits_move_nothing()
{
    Link link{(1ULL << 32U) - 50 * PERIOD, (1ULL << 32U) - 100 * PERIOD, {}};
    link.pairs(200); // the main board's low word wraps first, then the toolhead's
    TEST_ASSERT_TRUE(link.estimator.locked());
    assertNear(link.error());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_locks_at_the_sixteenth_pair);
    RUN_TEST(test_the_lock_is_kept_past_the_residual_that_grants_it);
    RUN_TEST(test_follows_a_skew_of_24_ppm);
    RUN_TEST(test_a_main_board_behind_the_toolhead_is_followed);
    RUN_TEST(test_one_stray_pair_changes_nothing);
    RUN_TEST(test_a_main_board_that_restarts_is_locked_to_again);
    RUN_TEST(test_the_wraps_of_32_bits_move_nothing);
    return UNITY_END();
}
