// Host test of the planner (motion/Planner.hpp, #72).
#include <cmath>
#include <cstdint>
#include <unity.h>

#include "vertex/motion/Planner.hpp"

using namespace vertex;
using core::Status;
using motion::PlannedBlock;
using motion::Planner;

void setUp() {}
void tearDown() {}

namespace
{

vertex::motion::Block queue[Planner::CAPACITY]; // static: 256 blocks
Planner planner{queue};

core::MachineConfig config(float accel = 1000.0F)
{
    core::MachineConfig c{};
    for (core::AxisConfig& a : c.axes) {
        a.steps_per_mm = 80.0F;
        a.max_speed_mm_s = 500.0F;
        a.max_accel_mm_s2 = accel;
    }
    c.extruder_steps_per_mm = 400.0F;
    c.extruder_max_speed_mm_s = 30.0F;
    c.extruder_max_accel_mm_s2 = 1000.0F;
    c.extruder_max_jump_mm_s = 5.0F;
    return c;
}

Status add(float x, float y, float z, float e = 0.0F, float feed = 100.0F)
{
    const float target[core::AXIS_COUNT] = {x, y, z};
    return planner.addMove(target, e, feed);
}

PlannedBlock popped()
{
    PlannedBlock pb;
    TEST_ASSERT_TRUE(planner.pop(pb));
    return pb;
}

} // namespace

void test_a_long_move_of_e_alone_does_not_stop_between_its_chunks()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(0.0F, 0.0F, 0.0F, 20.0F));
    TEST_ASSERT_EQUAL(Status::Ok, add(0.0F, 0.0F, 0.0F, 1.0F));
    TEST_ASSERT_EQUAL_FLOAT(0.0F, popped().v_in);
    for (uint32_t i = 0; i < 3; ++i) {
        TEST_ASSERT_TRUE(popped().v_in > 29.0F);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0F, popped().v_in); // the next move starts from rest
}

// The floor of the path speed does not raise the extruder above its limit.
void test_the_extruder_holds_its_speed_when_the_path_is_tiny_against_its_filament()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(0.5F, 0.0F, 0.0F, 1250.0F));
    TEST_ASSERT_TRUE(popped().block.nominal_v * (1250.0F / 0.5F) <= 30.01F);
}

// The adds of a long queue are planned in batches: those of the last, incomplete batch too before
// their turn comes, or the move brakes to rest at every block of its end.
void test_the_end_of_a_long_queue_does_not_stop_between_its_blocks()
{
    for (float length = 160.0F; length <= 240.0F; length += 5.0F) {
        planner.init(config());
        TEST_ASSERT_EQUAL(Status::Ok, add(length, 0.0F, 0.0F));
        PlannedBlock pb;
        TEST_ASSERT_TRUE(planner.pop(pb));
        uint32_t stops = 0;
        for (PlannedBlock next; planner.pop(next); pb = next) {
            stops += pb.v_out > 0.0F ? 0U : 1U;
            planner.release(1);
        }
        TEST_ASSERT_EQUAL_UINT32(0, stops);
        TEST_ASSERT_FLOAT_WITHIN(0.1F, 0.0F, pb.v_out); // the last one does
    }
}

void test_collinear_blocks_keep_the_speed()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(5.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, add(10.0F, 0.0F, 0.0F));
    const PlannedBlock first = popped();
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 0.0F, first.v_in);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 100.0F, first.v_out);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 0.0F, popped().v_out);
}

void test_job_limits_lower_the_speed_and_the_acceleration_and_never_raise_them()
{
    planner.init(config());
    planner.setLimits(40.0F, 200.0F);
    (void)add(20.0F, 0.0F, 0.0F, 0.0F, 100.0F);
    PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_FLOAT(40.0F, pb.block.nominal_v);
    TEST_ASSERT_EQUAL_FLOAT(200.0F, pb.block.accel);

    planner.init(config()); // a reset forgets them
    planner.setLimits(9000.0F, 90000.0F);
    planner.setLimits(0.0F, 0.0F); // and zero leaves a limit as it is
    (void)add(5.0F, 0.0F, 0.0F, 0.0F, 9000.0F);
    pb = popped();
    TEST_ASSERT_EQUAL_FLOAT(500.0F, pb.block.nominal_v);
    TEST_ASSERT_EQUAL_FLOAT(1000.0F, pb.block.accel);
}

void test_a_job_acceleration_near_zero_is_held_at_the_floor()
{
    planner.init(config());
    planner.setLimits(0.0F, 0.000001F);
    (void)add(5.0F, 0.0F, 0.0F);
    TEST_ASSERT_EQUAL_FLOAT(Planner::MIN_JOB_ACCEL_MM_S2, popped().block.accel);
}

void test_reversal_stops()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F);
    (void)add(0.0F, 0.0F, 0.0F);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 0.0F, popped().v_out);
}

void test_corner_speed_follows_the_junction_deviation()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F);
    (void)add(5.0F, 5.0F, 0.0F);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 10.99F, popped().v_out);
}

// E of the popped blocks, signed, with the queue left empty.
int32_t drainE()
{
    int32_t steps = 0;
    PlannedBlock pb;
    while (planner.pop(pb)) {
        const int32_t n = pb.block.k_last[motion::E_LANE] - pb.block.k_first[motion::E_LANE];
        steps += pb.block.steps[motion::E_LANE] < 0 ? -n : n;
    }
    planner.release(planner.poppedCount());
    return steps;
}

void test_e_alone_is_a_move_with_the_limits_of_the_extruder()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(0.0F, 0.0F, 0.0F, -2.0F));
    const PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_INT32(-800, pb.block.steps[motion::E_LANE]);
    TEST_ASSERT_EQUAL_INT32(800, pb.block.k_last[motion::E_LANE]);
    TEST_ASSERT_EQUAL_FLOAT(2.0F, pb.block.length_mm);
    TEST_ASSERT_EQUAL_FLOAT(30.0F, pb.block.nominal_v);
    TEST_ASSERT_EQUAL_FLOAT(1000.0F, pb.block.accel);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_in);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_out);
}

void test_the_moves_around_an_e_move_stop()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F);
    (void)add(5.0F, 0.0F, 0.0F, -2.0F);
    (void)add(10.0F, 0.0F, 0.0F);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, popped().v_out);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, popped().v_out);
}

void test_e_lowers_the_speed_of_a_mixed_move_by_its_share()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F, 2.5F); // half a mm of E for each mm
    const PlannedBlock pb = popped();
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 60.0F, pb.block.nominal_v);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 1000.0F, pb.block.accel); // X still bounds it
}

void test_a_change_of_flow_holds_the_junction_by_the_jump()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F);
    (void)add(10.0F, 0.0F, 0.0F, 1.0F); // the ratio goes from 0 to 0.2: 5 / 0.2 = 25 mm/s
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 25.0F, popped().v_out);
}

void test_fractions_of_an_e_step_do_not_drift()
{
    planner.init(config());
    int32_t steps = 0;
    for (int i = 1; i <= 1000; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(0.1F * static_cast<float>(i), 0.0F, 0.0F, 0.001F));
        steps += drainE();
    }
    TEST_ASSERT_INT32_WITHIN(1, 400, steps);
}

void test_a_move_under_one_e_step_is_kept_for_the_next()
{
    planner.init(config());
    int32_t steps = 0;
    for (int i = 0; i < 1000; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(0.0F, 0.0F, 0.0F, 0.001F));
        steps += drainE();
    }
    TEST_ASSERT_INT32_WITHIN(1, 400, steps);
}

void test_a_rejected_move_keeps_the_fraction_of_e()
{
    planner.init(config());
    (void)add(0.0F, 0.0F, 0.0F, 0.001F); // 0.4 step carried
    for (uint32_t i = 0; i < Planner::CAPACITY; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(i % 2 == 0 ? 5.0F : 0.0F, 0.0F, 0.0F));
    }
    TEST_ASSERT_EQUAL(Status::Rejected, add(5.0F, 0.0F, 0.0F, 0.001F));
    (void)drainE();
    (void)add(0.0F, 0.0F, 0.0F, 0.00075F); // 0.3 step: 0.7 rounds to one
    TEST_ASSERT_EQUAL_INT32(1, drainE());
}

void test_a_brake_splits_e_with_the_axes()
{
    planner.init(config(2000.0F));
    TEST_ASSERT_EQUAL(Status::Ok, add(5.0F, 0.0F, 0.0F, 1.0F)); // 400 steps of each
    const int32_t k[motion::LANES] = {};
    planner.brake(0, 0.0F, k, 50.0F);
    const PlannedBlock part = popped();
    planner.resume();
    const PlannedBlock rest = popped();
    TEST_ASSERT_TRUE(part.block.k_last[motion::E_LANE] > 0);
    TEST_ASSERT_EQUAL_INT32(part.block.k_last[motion::E_LANE], rest.block.k_first[motion::E_LANE]);
    TEST_ASSERT_EQUAL_INT32(400, rest.block.k_last[motion::E_LANE]);
}

void test_long_move_is_split_at_5_mm()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(23.0F, 0.0F, 0.0F, 1.0F));
    TEST_ASSERT_EQUAL_UINT32(5, planner.size());
    int32_t steps = 0;
    int32_t e_steps = 0;
    for (int i = 0; i < 5; ++i) {
        const PlannedBlock pb = popped();
        steps += pb.block.k_last[0] - pb.block.k_first[0];
        e_steps += pb.block.k_last[motion::E_LANE] - pb.block.k_first[motion::E_LANE];
        TEST_ASSERT_TRUE(pb.block.partLength() <= 5.0F);
    }
    TEST_ASSERT_EQUAL_INT32(1840, steps);
    TEST_ASSERT_EQUAL_INT32(400, e_steps);
}

void test_limits_apply_along_the_path()
{
    core::MachineConfig c = config();
    c.axes[0].max_speed_mm_s = 100.0F;
    c.axes[1].max_speed_mm_s = 300.0F;
    planner.init(c);
    (void)add(3.0F, 3.0F, 0.0F, 0.0F, 300.0F);
    const PlannedBlock pb = popped();
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 141.42F, pb.block.nominal_v);
    TEST_ASSERT_EQUAL_INT32(pb.block.k_last[0], pb.block.k_last[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 1414.2F, pb.block.accel);
}

void test_the_step_rate_limits_the_speed()
{
    core::MachineConfig c = config();
    c.axes[0].steps_per_mm = 400.0F;
    planner.init(c);
    (void)add(5.0F, 0.0F, 0.0F, 0.0F, 500.0F);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 100.0F, popped().block.nominal_v);
}

void test_move_under_one_step_queues_nothing_and_does_not_drift()
{
    planner.init(config());
    int32_t steps = 0;
    for (int i = 1; i <= 1000; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(static_cast<float>(i) * 0.004F, 0.0F, 0.0F));
        PlannedBlock pb;
        while (planner.pop(pb)) {
            steps += pb.block.k_last[0];
        }
        planner.release(planner.poppedCount());
    }
    TEST_ASSERT_EQUAL_INT32(320, steps);
}

// 239 adds: a pass at each of the first 31 and then at every 16th, the last one included.
void test_incremental_passes_match_full_passes()
{
    planner.init(config(2000.0F));
    uint32_t seed = 12345;
    const auto next = [&seed]() {
        seed = seed * 1103515245U + 12345U;
        return static_cast<float>((seed >> 16U) % 1000U) / 1000.0F;
    };
    float x = 0.0F;
    float y = 0.0F;
    for (int i = 0; i < 239; ++i) {
        // Every tenth move goes back along X: a sharp corner.
        x += i % 10 == 9 ? -1.0F : next() * 2.0F - 0.5F;
        y += i % 10 == 9 ? 0.0F : next() * 2.0F - 1.0F;
        TEST_ASSERT_EQUAL(Status::Ok, add(x, y, 0.0F, 0.0F, 50.0F + next() * 400.0F));
    }
    static PlannedBlock blocks[256];
    uint32_t n = 0;
    while (planner.pop(blocks[n])) {
        ++n;
    }
    static float entry[257];
    float exit_v2 = 0.0F;
    for (uint32_t i = n; i-- > 1;) {
        const motion::Block& b = blocks[i].block;
        const float reach = exit_v2 + 2.0F * b.accel * b.partLength();
        entry[i] = b.max_entry_v2 < reach ? b.max_entry_v2 : reach;
        exit_v2 = entry[i];
    }
    entry[0] = 0.0F;
    for (uint32_t i = 0; i + 1 < n; ++i) {
        const motion::Block& b = blocks[i].block;
        const float reach = entry[i] + 2.0F * b.accel * b.partLength();
        if (entry[i + 1] > reach) {
            entry[i + 1] = reach;
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        TEST_ASSERT_FLOAT_WITHIN(0.01F, std::sqrt(entry[i]), blocks[i].v_in);
    }
}

// A part of more than 2^31 ticks overflows the fixed-point times: the steps would come out at once.
void test_a_very_low_feed_is_raised_to_1_mm_per_minute()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(5.0F, 0.0F, 0.0F, 0.0F, 0.1F / 60.0F));
    const PlannedBlock pb = popped();
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5F, 1.0F / 60.0F, pb.block.nominal_v);
    motion::PartTiming part;
    motion::setupPart(part, pb, 0, 0);
    uint64_t previous = motion::stepTick(part, 0, 1);
    for (int32_t k = 2; k <= part.k_last[0]; ++k) {
        const uint64_t tick = motion::stepTick(part, 0, k);
        TEST_ASSERT_TRUE(tick > previous + 1'000'000);
        previous = tick;
    }
    TEST_ASSERT_TRUE(previous < 700'000'000); // 300 s
}

void test_full_queue_rejects_the_whole_move()
{
    planner.init(config());
    for (uint32_t i = 0; i < Planner::CAPACITY; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(i % 2 == 0 ? 5.0F : 0.0F, 0.0F, 0.0F));
    }
    TEST_ASSERT_EQUAL(Status::Rejected, add(5.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL_UINT32(Planner::CAPACITY, planner.size());
    (void)popped();
    planner.release(1);
    TEST_ASSERT_EQUAL(Status::Ok, add(5.0F, 0.0F, 0.0F));
}

void test_popped_blocks_hold_their_slots_until_released()
{
    planner.init(config());
    for (uint32_t i = 0; i < Planner::CAPACITY; ++i) {
        (void)add(i % 2 == 0 ? 5.0F : 0.0F, 0.0F, 0.0F);
    }
    for (int i = 0; i < 4; ++i) {
        (void)popped();
    }
    TEST_ASSERT_EQUAL_UINT32(4, planner.poppedCount());
    TEST_ASSERT_EQUAL(Status::Rejected, add(5.0F, 0.0F, 0.0F));
    planner.release(4);
    TEST_ASSERT_EQUAL_UINT32(0, planner.poppedCount());
    TEST_ASSERT_EQUAL(Status::Ok, add(5.0F, 0.0F, 0.0F));
}

// 100 mm along X in 20 blocks of 400 steps, three popped, braking from 100 mm/s: 2.5 mm.
void brakeAfterThree()
{
    planner.init(config(2000.0F));
    TEST_ASSERT_EQUAL(Status::Ok, add(100.0F, 0.0F, 0.0F));
    for (int i = 0; i < 3; ++i) {
        (void)popped();
    }
    const int32_t k[motion::LANES] = {};
    planner.brake(3, 0.0F, k, 100.0F);
}

void test_brake_stops_within_the_acceleration()
{
    brakeAfterThree();
    float v = 100.0F;
    float length = 0.0F;
    PlannedBlock pb;
    while (planner.pop(pb)) {
        TEST_ASSERT_FLOAT_WITHIN(0.01F, v, pb.v_in);
        TEST_ASSERT_TRUE(pb.v_out * pb.v_out >=
                         pb.v_in * pb.v_in - 2.0F * pb.block.accel * pb.block.partLength() - 1e-3F);
        v = pb.v_out;
        length += pb.block.partLength();
    }
    TEST_ASSERT_TRUE(planner.stopped());
    TEST_ASSERT_EQUAL_FLOAT(0.0F, v);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 2.5F, length);
}

void test_brake_splits_the_block_at_whole_steps()
{
    brakeAfterThree();
    const PlannedBlock part = popped();
    planner.resume();
    TEST_ASSERT_FALSE(planner.stopped());
    const PlannedBlock rest = popped();
    TEST_ASSERT_EQUAL_INT32(0, part.block.k_first[0]);
    TEST_ASSERT_EQUAL_INT32(200, part.block.k_last[0]);
    TEST_ASSERT_EQUAL_INT32(200, rest.block.k_first[0]);
    TEST_ASSERT_EQUAL_INT32(400, rest.block.k_last[0]);
}

void test_resume_starts_from_rest_and_covers_the_move()
{
    brakeAfterThree();
    const PlannedBlock part = popped();
    int32_t steps = 3 * 400 + part.block.k_last[0];
    planner.resume();
    PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_in);
    do {
        steps += pb.block.k_last[0] - pb.block.k_first[0];
    } while (planner.pop(pb));
    TEST_ASSERT_EQUAL_INT32(8000, steps);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_out);
}

void test_brake_from_a_trimmed_block()
{
    planner.init(config(2000.0F));
    (void)add(100.0F, 0.0F, 0.0F);
    (void)popped();
    const int32_t k[motion::LANES] = {200, 0, 0, 0};
    planner.brake(0, 0.5F, k, 50.0F);
    const PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_FLOAT(0.5F, pb.block.u_begin);
    TEST_ASSERT_EQUAL_INT32(200, pb.block.k_first[0]);
    TEST_ASSERT_EQUAL_FLOAT(50.0F, pb.v_in);
    TEST_ASSERT_TRUE(planner.stopped()); // 0.625 mm of the 2.5 left in the block
}

// In the last block, 1.5 mm from the end, already decelerating as planned.
void test_a_path_shorter_than_the_brake_ends_as_planned()
{
    planner.init(config(2000.0F));
    (void)add(100.0F, 0.0F, 0.0F);
    for (int i = 0; i < 20; ++i) {
        (void)popped();
    }
    const int32_t k[motion::LANES] = {280, 0, 0, 0};
    planner.brake(19, 0.7F, k, 77.46F);
    const PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_FLOAT(1.0F, pb.block.u_end);
    TEST_ASSERT_EQUAL_INT32(400, pb.block.k_last[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_out);
    TEST_ASSERT_TRUE(planner.empty());
    TEST_ASSERT_TRUE(planner.stopped());
}

void test_discard_drops_popped_and_queued_and_keeps_the_position()
{
    planner.init(config());
    (void)add(100.0F, 0.0F, 0.0F);
    (void)popped();
    planner.discard();
    TEST_ASSERT_EQUAL_UINT32(0, planner.size());
    TEST_ASSERT_EQUAL_UINT32(0, planner.poppedCount());
    TEST_ASSERT_EQUAL(Status::Ok, add(105.0F, 0.0F, 0.0F));
    const PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_INT32(400, pb.block.k_last[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_in);
}

void test_a_set_position_is_where_the_next_move_starts()
{
    planner.init(config());
    const float at[core::AXIS_COUNT] = {100.0F, 50.0F, 0.0F};
    planner.setPosition(at, 1U); // X only
    TEST_ASSERT_EQUAL(Status::Ok, add(102.0F, 1.0F, 0.0F));
    const PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_INT32(160, pb.block.k_last[0]);
    TEST_ASSERT_EQUAL_INT32(80, pb.block.k_last[1]);
}

// A block cannot last less than MIN_BLOCK_S at its nominal speed: the queue of parts holds a few
// dozen and a late motion task has to find some left (#130, ADR 0018).
void test_a_one_step_block_is_slowed_to_last_the_minimum()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(1.0F / 80.0F, 0.0F, 0.0F, 0.0F, 500.0F));
    const PlannedBlock pb = popped();
    TEST_ASSERT_FLOAT_WITHIN(0.5F, (1.0F / 80.0F) / Planner::MIN_BLOCK_S, pb.block.nominal_v);
    TEST_ASSERT_TRUE(pb.block.length_mm / pb.block.nominal_v >= Planner::MIN_BLOCK_S * 0.999F);
}

void test_a_block_that_lasts_long_enough_keeps_its_speed()
{
    planner.init(config());
    // 0.04 mm at 500 mm/s lasts 80 us, over the minimum.
    TEST_ASSERT_EQUAL(Status::Ok, add(0.04F, 0.0F, 0.0F, 0.0F, 500.0F));
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 500.0F, popped().block.nominal_v);
}

void test_no_block_of_a_path_of_short_segments_is_shorter_than_the_minimum()
{
    planner.init(config(100'000.0F));
    for (int i = 1; i <= 200; ++i) {
        const float x = static_cast<float>(i * (1 + i % 3)) / 80.0F; // one to three steps each
        TEST_ASSERT_EQUAL(Status::Ok, add(x, 0.0F, 0.0F, 0.0F, 500.0F));
    }
    PlannedBlock pb;
    uint32_t seen = 0;
    while (planner.pop(pb)) {
        TEST_ASSERT_TRUE(pb.block.length_mm / pb.block.nominal_v >= Planner::MIN_BLOCK_S * 0.999F);
        ++seen;
    }
    TEST_ASSERT_TRUE(seen > 100);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_long_move_of_e_alone_does_not_stop_between_its_chunks);
    RUN_TEST(test_the_extruder_holds_its_speed_when_the_path_is_tiny_against_its_filament);
    RUN_TEST(test_collinear_blocks_keep_the_speed);
    RUN_TEST(test_reversal_stops);
    RUN_TEST(test_e_alone_is_a_move_with_the_limits_of_the_extruder);
    RUN_TEST(test_the_moves_around_an_e_move_stop);
    RUN_TEST(test_e_lowers_the_speed_of_a_mixed_move_by_its_share);
    RUN_TEST(test_a_change_of_flow_holds_the_junction_by_the_jump);
    RUN_TEST(test_fractions_of_an_e_step_do_not_drift);
    RUN_TEST(test_a_move_under_one_e_step_is_kept_for_the_next);
    RUN_TEST(test_a_rejected_move_keeps_the_fraction_of_e);
    RUN_TEST(test_a_brake_splits_e_with_the_axes);
    RUN_TEST(test_corner_speed_follows_the_junction_deviation);
    RUN_TEST(test_long_move_is_split_at_5_mm);
    RUN_TEST(test_limits_apply_along_the_path);
    RUN_TEST(test_the_step_rate_limits_the_speed);
    RUN_TEST(test_move_under_one_step_queues_nothing_and_does_not_drift);
    RUN_TEST(test_incremental_passes_match_full_passes);
    RUN_TEST(test_a_very_low_feed_is_raised_to_1_mm_per_minute);
    RUN_TEST(test_full_queue_rejects_the_whole_move);
    RUN_TEST(test_popped_blocks_hold_their_slots_until_released);
    RUN_TEST(test_brake_stops_within_the_acceleration);
    RUN_TEST(test_brake_splits_the_block_at_whole_steps);
    RUN_TEST(test_resume_starts_from_rest_and_covers_the_move);
    RUN_TEST(test_brake_from_a_trimmed_block);
    RUN_TEST(test_a_path_shorter_than_the_brake_ends_as_planned);
    RUN_TEST(test_discard_drops_popped_and_queued_and_keeps_the_position);
    RUN_TEST(test_a_set_position_is_where_the_next_move_starts);
    RUN_TEST(test_a_one_step_block_is_slowed_to_last_the_minimum);
    RUN_TEST(test_a_block_that_lasts_long_enough_keeps_its_speed);
    RUN_TEST(test_no_block_of_a_path_of_short_segments_is_shorter_than_the_minimum);
    RUN_TEST(test_job_limits_lower_the_speed_and_the_acceleration_and_never_raise_them);
    RUN_TEST(test_a_job_acceleration_near_zero_is_held_at_the_floor);
    RUN_TEST(test_the_end_of_a_long_queue_does_not_stop_between_its_blocks);
    return UNITY_END();
}
