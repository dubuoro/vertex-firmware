// Host test of the time base (#33, ADR 0005): the Tick and Ticks types of core and the time map
// of proto.
#include <initializer_list>
#include <type_traits>
#include <unity.h>

#include "vertex/core/Tick.hpp"
#include "vertex/proto/TimeMap.hpp"

using namespace vertex;
using core::Status;
using core::Tick;
using core::Ticks;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint64_t TICKS_PER_S = 2'000'000; // 0.5 us
constexpr uint64_t TEN_HOURS = 10ULL * 3600ULL * TICKS_PER_S;

// Adding two absolute times must not compile (time §2).
template <typename A, typename B, typename = void>
struct Addable : std::false_type
{
};
template <typename A, typename B>
struct Addable<A, B, std::void_t<decltype(std::declval<A>() + std::declval<B>())>> : std::true_type
{
};
static_assert(Addable<Tick, Ticks>::value);
static_assert(!Addable<Tick, Tick>::value);
static_assert(!std::is_convertible_v<uint64_t, Tick> && !std::is_convertible_v<uint32_t, Ticks>);

} // namespace

void test_a_duration_added_to_a_time_crosses_32_bits()
{
    const Tick t(0xFFFF'FFF0ULL);
    const Tick later = t + Ticks(0x20);
    TEST_ASSERT_EQUAL_UINT64(0x1'0000'0010ULL, later.count());
    TEST_ASSERT_TRUE(t < later);
    TEST_ASSERT_TRUE((later - t) == Ticks(0x20));
}

void test_the_longest_duration_is_the_cap()
{
    const Tick a(0);
    const Tick b(0xFFFF'FFFFULL);
    TEST_ASSERT_EQUAL_UINT32(0xFFFF'FFFFU, (b - a).count());
}

void test_ten_hours_are_ordered_and_exact()
{
    // 10 hours at 2 MHz is about 2^36 ticks, beyond 32 bits.
    TEST_ASSERT_TRUE(TEN_HOURS > 0xFFFF'FFFFULL);
    Tick t(0);
    for (int i = 0; i < 36'000; ++i) {
        const Tick next = t + Ticks(static_cast<uint32_t>(TICKS_PER_S));
        TEST_ASSERT_TRUE(t < next);
        t = next;
    }
    TEST_ASSERT_EQUAL_UINT64(TEN_HOURS, t.count());
}

void test_map_without_skew_is_an_offset()
{
    proto::TimeMap map;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Status::Ok),
                            static_cast<uint8_t>(map.init(Tick(1000), Tick(5000), 0)));
    TEST_ASSERT_EQUAL_UINT64(5000, map.toMain(Tick(1000)).count());
    TEST_ASSERT_EQUAL_UINT64(8000, map.toMain(Tick(4000)).count());
}

void test_map_does_not_accumulate_error_over_ten_hours()
{
    // The main clock runs 24 ppm fast against the toolhead: every 100 ms (200,000 ticks) of the
    // toolhead is 200,004.8 ticks of the main board. The ideal after n periods is n * 1,000,024 / 5
    // by integer arithmetic, independent of the map.
    proto::TimeMap map;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Status::Ok),
                            static_cast<uint8_t>(map.init(Tick(0), Tick(0), 24'000)));
    for (uint64_t n = 0; n <= 360'000; n += 1'000) {
        const uint64_t ideal = n * 1'000'024ULL / 5ULL;
        const uint64_t got = map.toMain(Tick(n * 200'000ULL)).count();
        const uint64_t err = got > ideal ? got - ideal : ideal - got;
        TEST_ASSERT_TRUE_MESSAGE(err <= 1, "more than one tick from the ideal");
    }
}

void test_map_is_monotonic_for_either_sign_of_skew()
{
    const int32_t skews[3] = {24'000, -24'000, proto::TimeMap::MAX_SKEW_PPB};
    for (int32_t skew : skews) {
        proto::TimeMap map;
        TEST_ASSERT_EQUAL_UINT8(
            static_cast<uint8_t>(Status::Ok),
            static_cast<uint8_t>(map.init(Tick(7), Tick(9'000'000'000ULL), skew)));
        uint64_t prev = map.toMain(Tick(7)).count();
        for (uint64_t dt = 1; dt < 100'000; ++dt) {
            const uint64_t cur = map.toMain(Tick(7 + dt)).count();
            TEST_ASSERT_TRUE(cur >= prev);
            prev = cur;
        }
    }
}

void test_map_does_not_overflow_at_the_skew_limit_over_ten_hours()
{
    proto::TimeMap map;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(Status::Ok),
        static_cast<uint8_t>(map.init(Tick(0), Tick(0), proto::TimeMap::MAX_SKEW_PPB)));
    // 1,000 ppm of 10 hours is 36 s.
    TEST_ASSERT_EQUAL_UINT64(TEN_HOURS + TEN_HOURS / 1000, map.toMain(Tick(TEN_HOURS)).count());
}

void test_the_map_goes_back_to_within_a_tick()
{
    constexpr uint64_t HOUR = 3600ULL * TICKS_PER_S;
    for (int32_t skew : {24'000, -24'000, proto::TimeMap::MAX_SKEW_PPB}) {
        proto::TimeMap map;
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Status::Ok),
                                static_cast<uint8_t>(map.init(Tick(HOUR), Tick(7'000'000), skew)));
        // Before the reference too: a time a little older than the last pair.
        for (uint64_t at = HOUR - 1'000'000; at < 2 * HOUR; at += 33'333'331) {
            const uint64_t back = map.toToolhead(map.toMain(Tick(at < HOUR ? HOUR : at))).count();
            TEST_ASSERT_UINT64_WITHIN(1, at < HOUR ? HOUR : at, back);
        }
        TEST_ASSERT_UINT64_WITHIN(
            1, HOUR - 2'000'000,
            map.toToolhead(Tick(5'000'000)).count() +
                static_cast<uint64_t>(-2'000'000LL * skew / (1'000'000'000 + skew)));
    }
}

void test_a_skew_beyond_the_limit_is_refused()
{
    proto::TimeMap map;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(Status::SkewRange),
        static_cast<uint8_t>(map.init(Tick(0), Tick(0), proto::TimeMap::MAX_SKEW_PPB + 1)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(Status::SkewRange),
        static_cast<uint8_t>(map.init(Tick(0), Tick(0), -proto::TimeMap::MAX_SKEW_PPB - 1)));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_duration_added_to_a_time_crosses_32_bits);
    RUN_TEST(test_the_longest_duration_is_the_cap);
    RUN_TEST(test_ten_hours_are_ordered_and_exact);
    RUN_TEST(test_map_without_skew_is_an_offset);
    RUN_TEST(test_map_does_not_accumulate_error_over_ten_hours);
    RUN_TEST(test_map_is_monotonic_for_either_sign_of_skew);
    RUN_TEST(test_map_does_not_overflow_at_the_skew_limit_over_ten_hours);
    RUN_TEST(test_the_map_goes_back_to_within_a_tick);
    RUN_TEST(test_a_skew_beyond_the_limit_is_refused);
    return UNITY_END();
}
