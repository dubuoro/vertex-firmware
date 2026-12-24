#include <cmath>
#include <cstdint>
#include <unity.h>

#include "vertex/proto/StepSegments.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint32_t CAPACITY = 5000;
constexpr uint64_t FIRST = 100'000;
uint64_t ticks[CAPACITY];

// Encodes ticks[0..n) from an anchor, replays each segment from its fields alone and holds every
// step to the tolerance. Returns the number of segments.
uint32_t roundTrip(uint32_t n)
{
    const uint64_t gap = n > 1 ? ticks[1] - ticks[0] : 1000;
    proto::Replay encoder;
    proto::Replay player;
    encoder.anchor(ticks[0] - gap);
    player.anchor(ticks[0] - gap);
    uint32_t done = 0;
    uint32_t segments = 0;
    while (done < n) {
        proto::Segment segment;
        const uint32_t taken =
            proto::encodeSegment(encoder, ticks + done, n - done, false, segment);
        TEST_ASSERT_GREATER_THAN_UINT32(0, taken);
        TEST_ASSERT_EQUAL_UINT32(taken, segment.count);
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(0x0FFF'FFFFU, segment.interval);
        player.load(segment);
        for (uint32_t i = 0; i < taken; ++i) {
            TEST_ASSERT_UINT64_WITHIN(proto::STEP_TOLERANCE, ticks[done + i], player.next());
        }
        done += taken;
        ++segments;
    }
    return segments;
}

void test_a_constant_rate_is_one_segment()
{
    for (uint32_t i = 0; i < 1000; ++i) {
        ticks[i] = FIRST + 154U * i;
    }
    TEST_ASSERT_EQUAL_UINT32(1, roundTrip(1000));
}

void test_an_acceleration_stays_within_the_tolerance()
{
    // From 100 to 13,000 steps/s: v^2 = v0^2 + 2 a x, with a = 40,000 steps/s^2.
    constexpr float V0 = 100.0F;
    constexpr float A = 40'000.0F;
    uint32_t n = 0;
    for (; n < 2000; ++n) {
        const float x = static_cast<float>(n);
        const float s = (std::sqrt(V0 * V0 + 2.0F * A * x) - V0) / A;
        ticks[n] = FIRST + static_cast<uint64_t>(s * 2'000'000.0F);
    }
    TEST_ASSERT_LESS_THAN_UINT32(200, roundTrip(n));
}

void test_a_rippling_rate_stays_within_the_tolerance()
{
    float since = 0.0F; // seconds
    for (uint32_t i = 0; i < 3000; ++i) {
        const float rate = 13'000.0F * (1.0F + 0.1F * std::sin(6.2831853F * 50.0F * since));
        since += 1.0F / rate;
        ticks[i] = FIRST + static_cast<uint64_t>(since * 2'000'000.0F);
    }
    TEST_ASSERT_LESS_THAN_UINT32(600, roundTrip(3000));
}

void test_a_single_step_is_a_segment()
{
    ticks[0] = FIRST;
    TEST_ASSERT_EQUAL_UINT32(1, roundTrip(1));
}

void test_a_segment_holds_at_most_4095_steps()
{
    for (uint32_t i = 0; i < CAPACITY; ++i) {
        ticks[i] = FIRST + 300U * i;
    }
    TEST_ASSERT_EQUAL_UINT32(1, roundTrip(4095));
    TEST_ASSERT_EQUAL_UINT32(2, roundTrip(CAPACITY));
}

// A retraction: 400 steps to 30 mm/s at 2,000 mm/s2, the interval changing by hundreds of ticks a
// step at the ends.
void test_a_retraction_is_a_few_segments()
{
    constexpr float V = 12'000.0F; // steps/s
    constexpr float A = 800'000.0F;
    constexpr float RAMP = V * V / (2.0F * A); // steps
    constexpr float TOTAL = 2.0F * V / A + (400.0F - 2.0F * RAMP) / V;
    for (uint32_t i = 0; i < 400; ++i) {
        const float x = static_cast<float>(i + 1U);
        float at = V / A + (x - RAMP) / V;
        if (x <= RAMP) {
            at = std::sqrt(2.0F * x / A);
        } else if (x > 400.0F - RAMP) {
            at = TOTAL - std::sqrt(2.0F * (400.0F - x) / A);
        }
        ticks[i] = FIRST + static_cast<uint64_t>(at * 2'000'000.0F);
    }
    TEST_ASSERT_LESS_THAN_UINT32(40, roundTrip(400));
}

// The widest interval of the field, and the narrowest.
void test_the_ends_of_the_interval_field()
{
    for (uint32_t i = 0; i < 20; ++i) {
        ticks[i] = FIRST + 65'535U * i;
    }
    TEST_ASSERT_EQUAL_UINT32(1, roundTrip(20));
    for (uint32_t i = 0; i < 20; ++i) {
        ticks[i] = FIRST + 4U * i;
    }
    TEST_ASSERT_EQUAL_UINT32(1, roundTrip(20));
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_constant_rate_is_one_segment);
    RUN_TEST(test_an_acceleration_stays_within_the_tolerance);
    RUN_TEST(test_a_rippling_rate_stays_within_the_tolerance);
    RUN_TEST(test_a_single_step_is_a_segment);
    RUN_TEST(test_a_retraction_is_a_few_segments);
    RUN_TEST(test_a_segment_holds_at_most_4095_steps);
    RUN_TEST(test_the_ends_of_the_interval_field);
    return UNITY_END();
}
