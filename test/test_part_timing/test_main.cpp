// Host test of the step times of one part (motion/PartTiming.hpp, #72).
#include <cmath>
#include <initializer_list>
#include <unity.h>

#include "vertex/motion/PartTiming.hpp"

using namespace vertex;
using motion::PartTiming;
using motion::PlannedBlock;

void setUp() {}
void tearDown() {}

namespace
{

PlannedBlock block(int32_t x, int32_t y, int32_t z, float length, float v_in, float nominal,
                   float v_out, float accel, int32_t e = 0)
{
    PlannedBlock pb;
    const int32_t steps[core::AXIS_COUNT] = {x, y, z};
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        pb.block.steps[a] = steps[a];
        pb.block.k_last[a] = steps[a] < 0 ? -steps[a] : steps[a];
    }
    pb.block.steps[motion::E_LANE] = e;
    pb.block.k_last[motion::E_LANE] = e < 0 ? -e : e;
    pb.block.length_mm = length;
    pb.block.nominal_v = nominal;
    pb.block.accel = accel;
    pb.v_in = v_in;
    pb.v_out = v_out;
    return pb;
}

// Ticks from the start of the part at which the path has covered `s` mm: the trapezoid in float.
float idealTicks(const PlannedBlock& pb, float s)
{
    const float a = pb.block.accel;
    const float len = pb.block.length_mm;
    float vp = pb.block.nominal_v;
    const float peak = std::sqrt((2.0F * a * len + pb.v_in * pb.v_in + pb.v_out * pb.v_out) * 0.5F);
    if (peak < vp) {
        vp = peak;
    }
    const float da = (vp * vp - pb.v_in * pb.v_in) / (2.0F * a);
    const float dd = (vp * vp - pb.v_out * pb.v_out) / (2.0F * a);
    const float total = (vp - pb.v_in) / a + (vp - pb.v_out) / a + (len - da - dd) / vp;
    float t = 0.0F;
    if (s <= da) {
        t = (std::sqrt(pb.v_in * pb.v_in + 2.0F * a * s) - pb.v_in) / a;
    } else if (s <= len - dd) {
        t = (vp - pb.v_in) / a + (s - da) / vp;
    } else {
        const float left = len - s > 0.0F ? len - s : 0.0F;
        t = total - (std::sqrt(pb.v_out * pb.v_out + 2.0F * a * left) - pb.v_out) / a;
    }
    return t * static_cast<float>(motion::TICK_HZ);
}

void checkAgainstIdeal(const PlannedBlock& pb, int64_t frac_q)
{
    constexpr uint64_t START = 1'000'000;
    PartTiming p;
    motion::setupPart(p, pb, START, frac_q);
    const float offset = static_cast<float>(frac_q) / 4294967296.0F;
    for (uint8_t a = 0; a < motion::LANES; ++a) {
        const int32_t n = pb.block.k_last[a];
        uint64_t previous = 0;
        for (int32_t k = 1; k <= n; ++k) {
            const uint64_t tick = motion::stepTick(p, a, k);
            const float s = pb.block.length_mm * static_cast<float>(k) / static_cast<float>(n);
            TEST_ASSERT_FLOAT_WITHIN(1.0F, idealTicks(pb, s) + offset,
                                     static_cast<float>(tick - START));
            TEST_ASSERT_TRUE(tick > previous);
            previous = tick;
        }
    }
}

} // namespace

void test_cruise_part_steps_are_evenly_spaced()
{
    PartTiming p;
    motion::setupPart(p, block(400, 0, 0, 5.0F, 100.0F, 100.0F, 100.0F, 1000.0F), 0, 0);
    for (int32_t k = 1; k <= 400; ++k) {
        TEST_ASSERT_UINT64_WITHIN(1, static_cast<uint64_t>(k) * 250U, motion::stepTick(p, 0, k));
    }
}

void test_trapezoid_matches_the_closed_form()
{
    checkAgainstIdeal(block(400, 200, 100, 5.0F, 0.0F, 80.0F, 0.0F, 2000.0F), 0);
}

void test_triangle_part()
{
    checkAgainstIdeal(block(400, 200, 100, 5.0F, 0.0F, 500.0F, 0.0F, 1000.0F), 0);
}

void test_e_is_timed_like_an_axis()
{
    const PlannedBlock pb = block(400, 0, 0, 5.0F, 0.0F, 80.0F, 0.0F, 2000.0F, 150);
    checkAgainstIdeal(pb, 0);
    PartTiming p;
    motion::setupPart(p, pb, 0, 0);
    TEST_ASSERT_TRUE(motion::stepTick(p, motion::E_LANE, 150) <= (p.total_q >> 32U) + 1U);
}

void test_part_that_starts_mid_tick()
{
    checkAgainstIdeal(block(400, 200, 100, 5.0F, 10.0F, 100.0F, 20.0F, 1000.0F), 1LL << 31);
}

void test_duration_and_exit_speed()
{
    PartTiming p;
    motion::setupPart(p, block(400, 0, 0, 5.0F, 100.0F, 100.0F, 100.0F, 1000.0F), 0, 0);
    uint64_t tick = 0;
    int64_t frac = 0;
    motion::advanceCursor(tick, frac, p.total_q);
    TEST_ASSERT_UINT64_WITHIN(1, 100'000, tick);
    TEST_ASSERT_TRUE(p.ends_moving);
    motion::setupPart(p, block(400, 0, 0, 5.0F, 100.0F, 100.0F, 0.0F, 1000.0F), 0, 0);
    TEST_ASSERT_FALSE(p.ends_moving);
}

void checkRoot(uint64_t x)
{
    const uint64_t r = motion::isqrt64(x);
    TEST_ASSERT_TRUE(r * r <= x);
    TEST_ASSERT_TRUE(r == 0xFFFFFFFFULL || (r + 1) * (r + 1) > x);
}

// The floor of the square root, on each side of squares of every size and on scattered values.
void test_integer_square_root_is_exact()
{
    for (uint64_t x = 0; x < 70'000; ++x) {
        checkRoot(x);
    }
    checkRoot(UINT64_MAX);
    for (uint64_t root = 0x8000; root <= 0xFFFF; ++root) {
        for (const uint64_t r : {root, root << 16U, (root << 16U) | 0xFFFFU}) {
            checkRoot(r * r);
            checkRoot(r * r - 1);
            checkRoot(r * r + 2 * r);
        }
    }
    uint64_t x = 0x9E3779B97F4A7C15ULL;
    for (uint32_t i = 0; i < 1'000'000; ++i) {
        x ^= x << 13U;
        x ^= x >> 7U;
        x ^= x << 17U;
        checkRoot(x >> (i % 64U));
    }
}

// Cuts before, inside and after a 5 mm trapezoid from rest to 80 mm/s and back: 40 ms ramps of
// 1.6 mm each and 22.5 ms of cruise.
void test_cut_of_a_part()
{
    const PlannedBlock pb = block(400, 200, 100, 5.0F, 0.0F, 80.0F, 0.0F, 2000.0F, -150);
    PartTiming p;
    constexpr uint64_t START = 1'000'000;
    motion::setupPart(p, pb, START, 0);
    const uint64_t length = p.total_q >> 32U;
    for (uint64_t cut = START - 100; cut < START + length + 200; cut += 97) {
        const motion::CutPoint point = motion::cutPart(p, pb, cut);
        for (uint8_t a = 0; a < motion::LANES; ++a) {
            int32_t want = 0;
            while (want < p.k_last[a] && motion::stepTick(p, a, want + 1) < cut) {
                ++want;
            }
            TEST_ASSERT_EQUAL_INT32(want, point.k[a]);
            const float n = static_cast<float>(p.k_last[a]);
            TEST_ASSERT_FLOAT_WITHIN(1.5F / n, static_cast<float>(want) / n, point.u);
        }
        const float t = cut <= START ? 0.0F : static_cast<float>(cut - START) / 2.0e6F;
        const float total = static_cast<float>(length) / 2.0e6F;
        const float left = total > t ? total - t : 0.0F;
        const float ramp = 2000.0F * (t < left ? t : left);
        TEST_ASSERT_FLOAT_WITHIN(0.8F, ramp < 80.0F ? ramp : 80.0F, point.v);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_integer_square_root_is_exact);
    RUN_TEST(test_cruise_part_steps_are_evenly_spaced);
    RUN_TEST(test_trapezoid_matches_the_closed_form);
    RUN_TEST(test_triangle_part);
    RUN_TEST(test_e_is_timed_like_an_axis);
    RUN_TEST(test_part_that_starts_mid_tick);
    RUN_TEST(test_duration_and_exit_speed);
    RUN_TEST(test_cut_of_a_part);
    return UNITY_END();
}
