// Host test of the generator across its three contexts (motion/Motion.hpp, #72).
#include <array>
#include <cmath>
#include <cstdint>
#include <unity.h>
#include <vector>

#include "../heap_trap.hpp"
#include "vertex/motion/IExtrusionSink.hpp"
#include "vertex/motion/Motion.hpp"

using namespace vertex;
using core::Status;
using motion::Motion;
using motion::PauseState;

void setUp() {}
void tearDown() {}

namespace
{

Motion::Store engine_store; // static: the planner queue and the prepared parts
Motion engine{engine_store};
motion::Block reference_queue[motion::Planner::CAPACITY];
motion::Planner reference{reference_queue};

constexpr uint64_t FIRST_TICK = motion::RING_TICKS + motion::LEAD_TICKS;

core::MachineConfig config()
{
    core::MachineConfig c{};
    for (core::AxisConfig& a : c.axes) {
        a.steps_per_mm = 80.0F;
        a.max_speed_mm_s = 500.0F;
        a.max_accel_mm_s2 = 2000.0F;
    }
    c.extruder_steps_per_mm = 80.0F;
    c.extruder_max_speed_mm_s = 500.0F;
    c.extruder_max_accel_mm_s2 = 2000.0F;
    c.extruder_max_jump_mm_s = 5.0F;
    return c;
}

Status submit(float x, float y, float z, float feed = 100.0F)
{
    const float target[core::AXIS_COUNT] = {x, y, z};
    return engine.submit(target, 0.0F, feed);
}

struct Stream
{
    std::vector<uint64_t> edges[core::AXIS_COUNT];
    std::vector<uint64_t> dir_changes[core::AXIS_COUNT];
    uint32_t pulses_not_four_ticks = 0;
    int32_t net[core::AXIS_COUNT] = {}; // +1 with DIR high at the rising edge, -1 low, as the PCNT
    uint64_t ticks = 0;
    uint64_t high_since[core::AXIS_COUNT] = {};
    bool step[core::AXIS_COUNT] = {};
    bool dir[core::AXIS_COUNT] = {};

    void take(const std::array<uint8_t, hal::STEP_BUFFER_BYTES>& buffer)
    {
        for (const uint8_t byte : buffer) {
            for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
                const bool now = (byte & motion::stepLane(a)) != 0;
                if (now && !step[a]) {
                    edges[a].push_back(ticks);
                    net[a] += (byte & motion::dirLane(a)) != 0 ? 1 : -1;
                    high_since[a] = ticks;
                } else if (!now && step[a] && ticks - high_since[a] != motion::PULSE_TICKS) {
                    ++pulses_not_four_ticks;
                }
                step[a] = now;
                const bool level = (byte & motion::dirLane(a)) != 0;
                if (level != dir[a]) {
                    dir_changes[a].push_back(ticks);
                    dir[a] = level;
                }
            }
            ++ticks;
        }
    }
};

std::array<uint8_t, hal::STEP_BUFFER_BYTES> buffer{};

// The motion context and the interrupt in turn, until the stream has drained.
void run(Stream& s, uint32_t limit = 100'000)
{
    for (uint32_t i = 0; i < limit && !engine.idle(); ++i) {
        engine.service();
        engine.fill(buffer.data());
        s.take(buffer);
    }
    TEST_ASSERT_TRUE(engine.idle());
}

// The ticks of the edges if each block of the moves is set up one after the other.
std::vector<uint64_t> ideal(const std::vector<std::array<float, 3>>& path, uint8_t axis,
                            float feed = 100.0F)
{
    reference.init(config());
    for (const auto& p : path) {
        TEST_ASSERT_EQUAL(Status::Ok, reference.addMove(p.data(), 0.0F, feed));
    }
    std::vector<uint64_t> ticks;
    uint64_t cursor = FIRST_TICK;
    int64_t frac = 0;
    motion::PlannedBlock pb;
    while (reference.pop(pb)) {
        motion::PartTiming part;
        motion::setupPart(part, pb, cursor, frac);
        motion::advanceCursor(cursor, frac, part.total_q);
        for (int32_t k = part.k_first[axis] + 1; k <= part.k_last[axis]; ++k) {
            ticks.push_back(motion::stepTick(part, axis, k));
        }
    }
    return ticks;
}

} // namespace

namespace
{

// A turn of the motion context and one of the interrupt.
void turn(Stream& s)
{
    engine.service();
    engine.fill(buffer.data());
    s.take(buffer);
}

// Runs `fills` turns, asks for a pause and runs until the brake is over.
void pauseAfter(Stream& s, uint32_t fills)
{
    for (uint32_t i = 0; i < fills; ++i) {
        turn(s);
    }
    engine.pause();
    for (uint32_t i = 0; i < 10'000 && engine.pauseState() == PauseState::Braking; ++i) {
        turn(s);
    }
    TEST_ASSERT_TRUE(engine.pauseState() != PauseState::Braking);
}

size_t edgeCount(const Stream& s)
{
    return s.edges[0].size() + s.edges[1].size() + s.edges[2].size();
}

// The direction of every step of an axis, and the setup and hold of each change of the DIR line.
std::vector<bool> directions(const Stream& s, uint8_t axis)
{
    std::vector<bool> out;
    size_t change = 0;
    bool level = false;
    for (const uint64_t edge : s.edges[axis]) {
        while (change < s.dir_changes[axis].size() && s.dir_changes[axis][change] <= edge) {
            TEST_ASSERT_TRUE(edge >= s.dir_changes[axis][change] + motion::DIR_SETUP_TICKS);
            if (!out.empty()) {
                const uint64_t previous = s.edges[axis][out.size() - 1];
                TEST_ASSERT_TRUE(s.dir_changes[axis][change] >=
                                 previous + motion::PULSE_TICKS + motion::DIR_HOLD_TICKS);
            }
            level = !level;
            ++change;
        }
        out.push_back(level);
    }
    return out;
}

struct Recorder final : motion::IExtrusionSink
{
    std::vector<uint64_t> ticks;
    std::vector<int8_t> dirs;
    uint32_t ends = 0;
    uint32_t aborts = 0;
    size_t taken_at_abort = 0;
    bool full = false;

    Status push(const uint64_t* at, uint32_t count, int8_t dir) override
    {
        if (full) {
            return Status::Rejected;
        }
        for (uint32_t i = 0; i < count; ++i) {
            ticks.push_back(at[i]);
            dirs.push_back(dir);
        }
        return Status::Ok;
    }
    void endRun() override { ++ends; }
    void abort() override
    {
        ++aborts;
        taken_at_abort = ticks.size();
    }

    bool rising() const
    {
        for (size_t i = 1; i < ticks.size(); ++i) {
            if (ticks[i] <= ticks[i - 1]) {
                return false;
            }
        }
        return true;
    }
};

Status feed(float x, float e)
{
    const float target[core::AXIS_COUNT] = {x, 0.0F, 0.0F};
    return engine.submit(target, e, 100.0F);
}

// A turn, with nothing handed to the sink that a pause could still cut.
void eTurn(Stream& s, const Recorder& r)
{
    const uint64_t horizon = s.ticks + Motion::CUT_FILLS * hal::STEP_BUFFER_BYTES;
    engine.service();
    TEST_ASSERT_TRUE(r.ticks.empty() || r.ticks.back() < horizon);
    engine.fill(buffer.data());
    s.take(buffer);
}

void eRun(Stream& s, const Recorder& r)
{
    for (uint32_t i = 0; i < 100'000 && !engine.idle(); ++i) {
        eTurn(s, r);
    }
    TEST_ASSERT_TRUE(engine.idle());
}

void test_e_of_a_move_reaches_the_sink_with_its_exact_count()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.0F));
    Stream s;
    eRun(s, r);
    TEST_ASSERT_EQUAL_UINT32(1600, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(80, r.ticks.size());
    TEST_ASSERT_TRUE(r.rising());
    TEST_ASSERT_EQUAL_INT8(1, r.dirs.back());
    TEST_ASSERT_EQUAL_UINT32(1, r.ends);
}

void test_a_restart_aborts_the_sink()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.0F));
    engine.service();
    r.aborts = 0;
    engine.restart();
    TEST_ASSERT_EQUAL_UINT32(0, r.aborts); // the motion context's to tell
    const size_t before = r.ticks.size();
    engine.service();
    TEST_ASSERT_EQUAL_UINT32(1, r.aborts);
    TEST_ASSERT_EQUAL_size_t(before, r.taken_at_abort);
}

void test_e_alone_keeps_the_stream_busy_until_it_is_played()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(0.0F, -2.0F));
    Stream s;
    eRun(s, r);
    TEST_ASSERT_EQUAL_UINT32(0, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(160, r.ticks.size());
    TEST_ASSERT_EQUAL_INT8(-1, r.dirs.back());
    TEST_ASSERT_TRUE(s.ticks >= r.ticks.back() + hal::STEP_DRAIN_FILLS * hal::STEP_BUFFER_BYTES);
}

void test_a_pause_and_resume_keep_the_e_count()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(100.0F, 5.0F));
    Stream s;
    pauseAfter(s, 500);
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    for (uint32_t i = 0; i < 100; ++i) {
        eTurn(s, r);
    }
    const size_t held = r.ticks.size();
    TEST_ASSERT_TRUE(held > 0 && held < 400);
    TEST_ASSERT_TRUE(r.ticks.back() <= s.edges[0].back() + 1024);
    TEST_ASSERT_EQUAL_UINT32(1, r.ends);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    eRun(s, r);
    TEST_ASSERT_EQUAL_UINT32(400, r.ticks.size());
    TEST_ASSERT_TRUE(r.rising());
    TEST_ASSERT_EQUAL_UINT32(2, r.ends);
}

// The net steps of E the sink has for ticks up to `at`.
int32_t eAt(const Recorder& r, uint64_t at)
{
    int32_t n = 0;
    for (size_t i = 0; i < r.ticks.size() && r.ticks[i] <= at; ++i) {
        n += r.dirs[i];
    }
    return n;
}

// Rising, never closer than the extruder can step (500 mm/s at 80 steps/mm, 50 ticks).
bool stepsApart(const Recorder& r)
{
    for (size_t i = 1; i < r.ticks.size(); ++i) {
        if (r.ticks[i] < r.ticks[i - 1] + 50) {
            return false;
        }
    }
    return true;
}

// As eTurn, and no step so late that the pins, a ring behind, have less than 10 ms of it.
void advanceRun(Stream& s, const Recorder& r)
{
    for (uint32_t i = 0; i < 100'000 && !engine.idle(); ++i) {
        const size_t before = r.ticks.size();
        const uint64_t filled = s.ticks;
        eTurn(s, r);
        if (r.ticks.size() > before) {
            TEST_ASSERT_TRUE(r.ticks[before] + motion::RING_TICKS >= filled + 20'000);
        }
    }
    TEST_ASSERT_TRUE(engine.idle());
}

// X 100 mm and E 10 mm at 100 mm/s: in the cruise E leads by K times its speed, 80 steps at 0.1 s.
void test_an_advance_leads_in_the_cruise_and_ends_on_the_exact_count()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.1F));
    TEST_ASSERT_EQUAL(Status::Ok, feed(100.0F, 10.0F));
    Stream s;
    advanceRun(s, r);
    TEST_ASSERT_EQUAL_UINT32(8000, s.edges[0].size());
    for (const size_t x : {3000U, 4000U, 5000U}) {
        TEST_ASSERT_INT32_WITHIN(2, static_cast<int32_t>(x / 10U) + 80, eAt(r, s.edges[0][x]));
    }
    TEST_ASSERT_EQUAL_INT32(800, eAt(r, UINT64_MAX));
    TEST_ASSERT_TRUE(r.ticks.size() > 800); // the advance is taken back at the end
    // The stream starts from 0: E, which leads the move, is as far from it as a move without one.
    TEST_ASSERT_TRUE(r.ticks.front() >= FIRST_TICK);
    TEST_ASSERT_TRUE(stepsApart(r));
    TEST_ASSERT_EQUAL_UINT32(1, r.ends);
}

void test_an_advance_of_zero_leaves_the_times_of_e_as_they_were()
{
    Recorder plain;
    engine.init(config(), &plain);
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.0F));
    Stream a;
    eRun(a, plain);
    Recorder zero;
    engine.init(config(), &zero);
    TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.1F));
    TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.0F));
    Stream b;
    eRun(b, zero);
    TEST_ASSERT_EQUAL_size_t(plain.ticks.size(), zero.ticks.size());
    TEST_ASSERT_EQUAL_UINT64_ARRAY(plain.ticks.data(), zero.ticks.data(), plain.ticks.size());
}

// A travel after an extrusion, at full speed through the junction, and a retraction after it.
void test_an_advance_through_a_travel_and_a_retraction_keeps_the_count()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.1F));
    TEST_ASSERT_EQUAL(Status::Ok, feed(50.0F, 5.0F));
    TEST_ASSERT_EQUAL(Status::Ok, feed(100.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, feed(100.0F, -2.0F));
    Stream s;
    advanceRun(s, r);
    TEST_ASSERT_EQUAL_INT32(400 - 160, eAt(r, UINT64_MAX));
    TEST_ASSERT_TRUE(stepsApart(r));
}

void test_an_advance_keeps_the_count_through_pauses()
{
    for (const uint32_t fills : {0U, 70U, 200U, 500U, 900U, 1900U}) {
        Recorder r;
        engine.init(config(), &r);
        TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.1F));
        TEST_ASSERT_EQUAL(Status::Ok, feed(100.0F, 10.0F));
        Stream s;
        pauseAfter(s, fills);
        for (uint32_t i = 0; i < 200; ++i) {
            eTurn(s, r);
        }
        if (engine.pauseState() == PauseState::Held) {
            TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
        }
        advanceRun(s, r);
        TEST_ASSERT_EQUAL_INT32(800, eAt(r, UINT64_MAX));
        TEST_ASSERT_TRUE(stepsApart(r));
    }
}

// Many short blocks, and the advance set while the first move is under way.
void test_an_advance_set_on_the_way_and_over_many_moves_keeps_the_count()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(10.0F, 1.0F));
    Stream s;
    eTurn(s, r);
    TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.05F));
    for (int i = 1; i <= 20; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, feed(10.0F + 0.2F * static_cast<float>(i), 0.025F));
    }
    advanceRun(s, r);
    TEST_ASSERT_EQUAL_INT32(120, eAt(r, UINT64_MAX));
    TEST_ASSERT_TRUE(stepsApart(r));
}

// At 30 mm/s a brake is short, and ends before the next move.
Status slow(float x, float e)
{
    const float target[core::AXIS_COUNT] = {x, 0.0F, 0.0F};
    return engine.submit(target, e, 30.0F);
}

// A pause while the advance is prepared and not yet followed: a full sink holds the hand-over.
void test_a_pause_at_the_hand_over_to_the_advance_keeps_the_count()
{
    for (uint32_t fills = 600; fills <= 760; fills += 5) {
        Recorder r;
        engine.init(config(), &r);
        TEST_ASSERT_EQUAL(Status::Ok, slow(10.0F, 1.0F));
        TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.05F));
        TEST_ASSERT_EQUAL(Status::Ok, slow(20.0F, 1.0F));
        Stream s;
        r.full = true;
        pauseAfter(s, fills);
        r.full = false;
        for (uint32_t i = 0; i < 200; ++i) {
            turn(s);
        }
        // Held: E is where X is, 1 mm of filament in 10, with nothing left for later.
        TEST_ASSERT_INT32_WITHIN(2, static_cast<int32_t>(s.edges[0].size() / 10U),
                                 eAt(r, UINT64_MAX));
        if (engine.pauseState() == PauseState::Held) {
            TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
        }
        run(s);
        TEST_ASSERT_EQUAL_INT32(160, eAt(r, UINT64_MAX));
    }
}

// Short moves after the advance is set: E goes on through the hand-over, with no hole in it.
void test_the_hand_over_to_the_advance_leaves_no_hole_in_e()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(5.0F, 0.5F));
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.5F));
    Stream s;
    for (int i = 0; i < 10; ++i) {
        eTurn(s, r);
    }
    // Short moves after the advance is set, taken at speed from the plain ones.
    TEST_ASSERT_EQUAL(Status::Ok, engine.setPressureAdvance(0.001F));
    for (int i = 1; i <= 25; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F + 0.2F * static_cast<float>(i), 0.02F));
    }
    advanceRun(s, r);
    TEST_ASSERT_EQUAL_INT32(200, eAt(r, UINT64_MAX));
    // 1 mm of filament in 10 of X, and an advance of one step: E never falls behind X.
    for (size_t x = 100; x < s.edges[0].size(); x += 10) {
        const int32_t lead = eAt(r, s.edges[0][x]) - static_cast<int32_t>(x / 10U);
        TEST_ASSERT_TRUE(lead >= -3 && lead <= 4);
    }
}

void test_a_full_sink_loses_no_step()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.0F));
    Stream s;
    r.full = true;
    for (uint32_t i = 0; i < 100; ++i) {
        eTurn(s, r);
    }
    TEST_ASSERT_EQUAL_UINT32(0, r.ticks.size());
    r.full = false;
    eRun(s, r);
    TEST_ASSERT_EQUAL_UINT32(80, r.ticks.size());
    TEST_ASSERT_TRUE(r.rising());
}

void test_a_restart_drops_what_was_not_pushed()
{
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(100.0F, 5.0F));
    Stream s;
    for (uint32_t i = 0; i < 500; ++i) {
        eTurn(s, r);
    }
    const size_t pushed = r.ticks.size();
    TEST_ASSERT_TRUE(pushed > 0 && pushed < 400);
    r.aborts = 0;
    engine.restart();
    for (uint32_t i = 0; i < 200; ++i) {
        engine.service();
    }
    TEST_ASSERT_EQUAL_UINT32(pushed, r.ticks.size());
    TEST_ASSERT_EQUAL_UINT32(0, r.ends); // aborted, not ended
    TEST_ASSERT_EQUAL_UINT32(1, r.aborts);
    TEST_ASSERT_FALSE(engine.starved());
}

void test_no_sink_still_moves()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 1.0F));
    Stream with_e;
    run(with_e);
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, feed(20.0F, 0.0F));
    Stream without;
    run(without);
    TEST_ASSERT_TRUE(with_e.edges[0] == without.edges[0]);
}

void test_pause_holds_and_resume_keeps_the_count()
{
    for (const uint32_t fills : {0U, 1U, 70U, 200U, 900U, 1900U}) {
        engine.init(config());
        TEST_ASSERT_EQUAL(Status::Ok, submit(100.0F, 0.0F, 0.0F));
        Stream s;
        pauseAfter(s, fills);
        TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
        const size_t held = edgeCount(s);
        TEST_ASSERT_TRUE(held < 8000);
        for (uint32_t i = 0; i < 200; ++i) {
            turn(s);
        }
        TEST_ASSERT_EQUAL_UINT32(held, edgeCount(s));
        TEST_ASSERT_FALSE(engine.idle());
        TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
        run(s);
        TEST_ASSERT_EQUAL_UINT32(8000, s.edges[0].size());
        TEST_ASSERT_EQUAL_UINT32(0, s.pulses_not_four_ticks);
        TEST_ASSERT_FALSE(engine.starved());
    }
}

// What the bench compares with the pins (#368): the pulses with their direction, pauses and turns
// included, and an axis with its DIR inverted.
void test_the_step_count_equals_the_pulses_of_the_stream()
{
    core::MachineConfig c = config();
    c.axes[1].invert_direction = true;
    engine.init(c);
    int32_t steps[core::AXIS_COUNT] = {};
    engine.takeSteps(steps); // what earlier tests left
    TEST_ASSERT_EQUAL(Status::Ok, submit(100.0F, 30.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 0.0F, 1.0F));
    Stream s;
    pauseAfter(s, 70);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    run(s);
    engine.takeSteps(steps);
    TEST_ASSERT_EQUAL_INT32(1600, steps[0]); // 20 mm
    TEST_ASSERT_EQUAL_INT32(0, steps[1]);    // there and back
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        TEST_ASSERT_EQUAL_INT32(s.net[a], steps[a]);
    }
    engine.takeSteps(steps);
    TEST_ASSERT_EQUAL_INT32(0, steps[0]);
}

void test_pause_brakes_within_the_ring_and_the_acceleration()
{
    constexpr uint32_t FILLS = 500;
    constexpr uint64_t BOUND = (FILLS + Motion::CUT_FILLS + 2) * 1024 + 100'000; // v / a
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(100.0F, 0.0F, 0.0F));
    Stream s;
    pauseAfter(s, FILLS);
    TEST_ASSERT_TRUE(s.edges[0].back() < BOUND);
    TEST_ASSERT_TRUE(engine.lastPauseTicks() > 100'000);
    TEST_ASSERT_TRUE(engine.lastPauseTicks() < BOUND - FILLS * 1024);
    constexpr size_t WINDOW = 20;
    float speed = 0.0F;
    float at = 0.0F;
    for (size_t i = 0; i + WINDOW < s.edges[0].size(); i += WINDOW) {
        const float t0 = static_cast<float>(s.edges[0][i]) / 2.0e6F;
        const float t1 = static_cast<float>(s.edges[0][i + WINDOW]) / 2.0e6F;
        const float v = static_cast<float>(WINDOW) / 80.0F / (t1 - t0);
        const float mid = 0.5F * (t0 + t1);
        if (i > 0) {
            TEST_ASSERT_TRUE(std::fabs(v - speed) <= 1.05F * 2000.0F * (mid - at));
        }
        speed = v;
        at = mid;
    }
}

// Pauses at pseudo-random fills, once or twice, and compares every step with the run left alone.
void pauseAtRandom(const core::MachineConfig& c, const std::vector<std::array<float, 3>>& path,
                   uint32_t rounds)
{
    const auto start = [&]() {
        engine.init(c);
        for (const auto& p : path) {
            TEST_ASSERT_EQUAL(Status::Ok, engine.submit(p.data(), 0.0F, 100.0F));
        }
    };
    start();
    Stream plain;
    run(plain);
    const uint32_t total = static_cast<uint32_t>(plain.ticks / hal::STEP_BUFFER_BYTES);
    uint32_t seed = 12345;
    const auto next = [&seed](uint32_t below) {
        seed = seed * 1103515245U + 12345U;
        return (seed >> 8U) % below;
    };
    for (uint32_t round = 0; round < rounds; ++round) {
        start();
        Stream s;
        uint32_t at = next(total);
        for (uint32_t pauses = 1 + round % 2; pauses > 0; --pauses) {
            pauseAfter(s, at);
            if (engine.pauseState() == PauseState::Held) {
                TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
            }
            at = next(200);
        }
        run(s);
        TEST_ASSERT_FALSE(engine.starved());
        TEST_ASSERT_EQUAL_UINT32(0, s.pulses_not_four_ticks);
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            TEST_ASSERT_EQUAL_UINT32(plain.edges[a].size(), s.edges[a].size());
            TEST_ASSERT_TRUE(directions(plain, a) == directions(s, a));
        }
    }
}

void test_pause_at_random_points_of_a_path()
{
    std::vector<std::array<float, 3>> path = {
        {10.0F, 0.0F, 0.0F}, {10.0F, 10.0F, 0.0F}, {0.0F, 10.0F, 0.0F}, {0.0F, 0.0F, 0.0F}};
    for (int i = 1; i <= 24; ++i) {
        const float a = static_cast<float>(i) * 0.2617994F;
        path.push_back({5.0F * std::sin(a), 5.0F - 5.0F * std::cos(a), 0.0F});
    }
    pauseAtRandom(config(), path, 200);
}

// Moves shorter than a buffer that turn each time: a cut beside a change of the DIR line.
void test_pause_among_reversals()
{
    core::MachineConfig c = config();
    for (core::AxisConfig& a : c.axes) {
        a.max_accel_mm_s2 = 1.0e5F;
    }
    std::vector<std::array<float, 3>> path;
    for (int i = 0; i < 30; ++i) {
        const float out = i % 2 == 0 ? 0.5F : 0.0F;
        path.push_back({out, out, static_cast<float>(i + 1) * 0.0125F});
    }
    pauseAtRandom(c, path, 100);
}

void test_pause_near_the_end_finishes()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    Stream s;
    while (s.edges[0].size() < 640) {
        turn(s);
    }
    pauseAfter(s, 0);
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::None);
    TEST_ASSERT_EQUAL(Status::Rejected, engine.resume());
    run(s);
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[0].size());
    TEST_ASSERT_FALSE(engine.starved());
}

void test_moves_queued_while_paused_follow()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 0.0F, 0.0F));
    Stream s;
    pauseAfter(s, 200);
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 10.0F, 0.0F));
    turn(s);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    run(s);
    TEST_ASSERT_EQUAL_UINT32(1600, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[1].size());
}

// Nothing has been put out: the move resumes as a fresh one, with the whole ring ahead of it, as
// the output fills every buffer before it starts.
void test_a_pause_before_the_first_part_keeps_the_lead()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    engine.pause();
    engine.service();
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    engine.service();
    Stream s;
    for (size_t i = 0; i < hal::STEP_BUFFER_COUNT; ++i) {
        engine.fill(buffer.data());
        s.take(buffer);
    }
    run(s);
    TEST_ASSERT_TRUE(s.edges[0].front() >= FIRST_TICK);
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[0].size());
}

// The output must not be started, and filled from another core, while a cut is still to be made.
void test_ready_waits_for_a_pause_to_be_carried_out()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    engine.service();
    TEST_ASSERT_TRUE(engine.ready());
    engine.pause();
    TEST_ASSERT_FALSE(engine.ready());
    engine.service();
    TEST_ASSERT_TRUE(engine.ready());
    Stream s;
    pauseAfter(s, 0);
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    run(s);
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[0].size());
}

void test_requests_between_two_turns_of_the_motion_task()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(100.0F, 0.0F, 0.0F));
    Stream s;
    pauseAfter(s, 300);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    engine.pause(); // before the motion task has seen the resume
    TEST_ASSERT_EQUAL(Status::Ok, submit(100.0F, 10.0F, 0.0F)); // while braking
    pauseAfter(s, 0);
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    run(s);
    TEST_ASSERT_EQUAL_UINT32(8000, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[1].size());
}

void test_restart_drops_a_held_move()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 0.0F, 0.0F));
    Stream first;
    pauseAfter(first, 200);
    engine.restart();
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::None);
    TEST_ASSERT_EQUAL(Status::Ok, submit(22.0F, 0.0F, 0.0F));
    engine.service();
    Stream second;
    run(second);
    TEST_ASSERT_EQUAL_UINT32(160, second.edges[0].size());
}

} // namespace

void test_three_axis_move_emits_every_step()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 10.0F, 2.5F, 300.0F));
    Stream s;
    run(s);
    TEST_ASSERT_EQUAL_UINT32(1600, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[1].size());
    TEST_ASSERT_EQUAL_UINT32(200, s.edges[2].size());
    TEST_ASSERT_EQUAL_UINT32(0, s.pulses_not_four_ticks);
    TEST_ASSERT_FALSE(engine.starved());
}

void test_edges_follow_the_ideal_over_a_path()
{
    std::vector<std::array<float, 3>> path = {
        {10.0F, 0.0F, 0.0F}, {10.0F, 10.0F, 0.0F}, {0.0F, 10.0F, 0.0F}, {0.0F, 0.0F, 0.0F}};
    for (int i = 1; i <= 24; ++i) {
        const float a = static_cast<float>(i) * 0.2617994F;
        path.push_back({5.0F * std::sin(a), 5.0F - 5.0F * std::cos(a), 0.0F});
    }
    engine.init(config());
    for (const auto& p : path) {
        TEST_ASSERT_EQUAL(Status::Ok, engine.submit(p.data(), 0.0F, 100.0F));
    }
    Stream s;
    run(s);
    for (uint8_t axis = 0; axis < 2; ++axis) {
        const std::vector<uint64_t> want = ideal(path, axis);
        TEST_ASSERT_EQUAL_UINT32(want.size(), s.edges[axis].size());
        for (size_t i = 0; i < want.size(); ++i) {
            TEST_ASSERT_UINT64_WITHIN(1, want[i], s.edges[axis][i]);
        }
    }
}

// Every step of every axis comes out, and within 1 tick of the ideal (ADR 0007, phase 2 criterion).
void expectEdgesFollowTheIdeal(const std::vector<std::array<float, 3>>& path, float feed)
{
    TEST_ASSERT_TRUE(path.size() <= Motion::REQUESTS); // none is taken before the stream runs
    engine.init(config());
    for (const auto& p : path) {
        TEST_ASSERT_EQUAL(Status::Ok, engine.submit(p.data(), 0.0F, feed));
    }
    Stream s;
    run(s);
    TEST_ASSERT_FALSE(engine.starved());
    TEST_ASSERT_EQUAL_UINT32(0, s.pulses_not_four_ticks);
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const std::vector<uint64_t> want = ideal(path, axis, feed);
        TEST_ASSERT_EQUAL_UINT32(want.size(), s.edges[axis].size());
        for (size_t i = 0; i < want.size(); ++i) {
            TEST_ASSERT_UINT64_WITHIN(1, want[i], s.edges[axis][i]);
        }
    }
}

void test_edges_follow_the_ideal_on_a_helix()
{
    std::vector<std::array<float, 3>> path;
    for (int i = 1; i <= 28; ++i) {
        const float a = static_cast<float>(i) * 0.2243995F;
        path.push_back(
            {5.0F * std::sin(a), 5.0F - 5.0F * std::cos(a), 0.1F * static_cast<float>(i)});
    }
    expectEdgesFollowTheIdeal(path, 100.0F);
}

void test_edges_follow_the_ideal_on_reversals_of_all_three_axes()
{
    std::vector<std::array<float, 3>> path;
    for (int i = 0; i < 10; ++i) {
        path.push_back({10.0F, 5.0F, 2.5F});
        path.push_back({0.0F, 0.0F, 0.0F});
        path.push_back({-3.0F, 7.0F, -1.0F});
    }
    expectEdgesFollowTheIdeal(path, 100.0F);
}

void test_edges_follow_the_ideal_on_moves_near_one_step()
{
    // 0.0125 mm is one step at 80 steps/mm: moves of 0 to 3 steps on each axis, in a fixed order.
    std::vector<std::array<float, 3>> path;
    float at[3] = {0.0F, 0.0F, 0.0F};
    uint32_t seed = 12345;
    for (int i = 0; i < 30; ++i) {
        for (float& v : at) {
            seed = seed * 1664525U + 1013904223U;
            v += (static_cast<float>((seed >> 16) % 7U) - 3.0F) * 0.0125F;
        }
        path.push_back({at[0], at[1], at[2]});
    }
    expectEdgesFollowTheIdeal(path, 100.0F);
}

void test_edges_follow_the_ideal_on_long_diagonals_at_speed()
{
    // Several 5 mm blocks each, at a feed above what the acceleration reaches in one block.
    expectEdgesFollowTheIdeal({{150.0F, 90.0F, 40.0F}, {10.0F, 120.0F, 5.0F}, {0.0F, 0.0F, 0.0F}},
                              400.0F);
}

void test_dir_changes_4_ticks_before_and_after()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(5.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, submit(0.0F, 0.0F, 0.0F));
    Stream s;
    run(s);
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(2, s.dir_changes[0].size()); // high for the way out, low for back
    const uint64_t back = s.dir_changes[0][1];
    TEST_ASSERT_TRUE(back >= s.edges[0][399] + motion::PULSE_TICKS + motion::DIR_HOLD_TICKS);
    TEST_ASSERT_TRUE(s.edges[0][400] >= back + motion::DIR_SETUP_TICKS);
    TEST_ASSERT_TRUE(s.edges[0][0] >= s.dir_changes[0][0] + motion::DIR_SETUP_TICKS);
}

void test_an_inverted_axis_drives_the_direction_line_the_other_way()
{
    core::MachineConfig c = config();
    c.axes[0].invert_direction = true;
    engine.init(c);
    TEST_ASSERT_EQUAL(Status::Ok, submit(-5.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, submit(0.0F, 0.0F, 0.0F));
    Stream s;
    run(s);
    TEST_ASSERT_EQUAL_UINT32(800, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(2, s.dir_changes[0].size());
    TEST_ASSERT_TRUE(s.dir_changes[0][0] < s.edges[0][0]); // high from the start, towards minus
    TEST_ASSERT_TRUE(s.dir_changes[0][1] > s.edges[0][399]);
}

// One step each way with an acceleration that makes a move shorter than a buffer: X and Y turn
// several times in the same buffer, while Z keeps its level.
void test_several_dir_changes_in_one_buffer()
{
    core::MachineConfig c = config();
    for (core::AxisConfig& a : c.axes) {
        a.max_accel_mm_s2 = 1.0e7F;
    }
    engine.init(c);
    constexpr uint32_t MOVES = 20;
    constexpr float STEP = 0.0125F;
    for (uint32_t i = 0; i < MOVES; ++i) {
        const float out = i % 2 == 0 ? STEP : 0.0F;
        TEST_ASSERT_EQUAL(Status::Ok, submit(out, out, static_cast<float>(i + 1) * STEP, 500.0F));
    }
    Stream s;
    run(s);
    for (uint8_t a = 0; a < 2; ++a) {
        TEST_ASSERT_EQUAL_UINT32(MOVES, s.edges[a].size());
        TEST_ASSERT_EQUAL_UINT32(MOVES, s.dir_changes[a].size());
        for (uint32_t i = 0; i < MOVES; ++i) {
            TEST_ASSERT_TRUE(s.edges[a][i] >= s.dir_changes[a][i] + motion::DIR_SETUP_TICKS);
            if (i + 1 < MOVES) {
                TEST_ASSERT_TRUE(s.dir_changes[a][i + 1] >=
                                 s.edges[a][i] + motion::PULSE_TICKS + motion::DIR_HOLD_TICKS);
            }
        }
    }
    TEST_ASSERT_EQUAL_UINT32(MOVES, s.edges[2].size());
    TEST_ASSERT_EQUAL_UINT32(1, s.dir_changes[2].size());
    bool shared = false;
    for (uint32_t i = 2; i < MOVES; ++i) {
        shared = shared || s.dir_changes[0][i] / hal::STEP_BUFFER_BYTES ==
                               s.dir_changes[0][i - 2] / hal::STEP_BUFFER_BYTES;
    }
    TEST_ASSERT_TRUE(shared); // the case under test happened
}

void test_the_first_64_buffers_are_empty()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(5.0F, 0.0F, 0.0F));
    engine.service();
    TEST_ASSERT_TRUE(engine.ready());
    for (size_t i = 0; i < hal::STEP_BUFFER_COUNT; ++i) {
        engine.fill(buffer.data());
        for (const uint8_t byte : buffer) {
            TEST_ASSERT_EQUAL_UINT8(0, byte & 7U);
        }
    }
}

void test_starved_when_service_stops_mid_move()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(200.0F, 0.0F, 0.0F));
    engine.service();
    for (uint32_t i = 0; i < 2000 && !engine.starved(); ++i) {
        engine.fill(buffer.data());
    }
    TEST_ASSERT_TRUE(engine.starved());
    engine.restart();
    engine.service();
    TEST_ASSERT_FALSE(engine.starved());
}

void test_idle_after_drain_only()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(1.0F, 0.0F, 0.0F));
    TEST_ASSERT_FALSE(engine.idle());
    Stream s;
    uint32_t after_last = 0;
    size_t seen = 0;
    while (!engine.idle()) {
        engine.service();
        engine.fill(buffer.data());
        s.take(buffer);
        after_last = s.edges[0].size() == seen ? after_last + 1 : 0;
        seen = s.edges[0].size();
        TEST_ASSERT_TRUE(s.ticks < 2'000'000);
    }
    TEST_ASSERT_EQUAL_UINT32(80, seen);
    TEST_ASSERT_TRUE(after_last + 1 >= hal::STEP_DRAIN_FILLS);
}

// The stream stops and starts again at tick 0; the planner keeps the position.
void test_a_restart_keeps_the_position()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(5.0F, 0.0F, 0.0F));
    Stream first;
    run(first);
    engine.restart();
    TEST_ASSERT_EQUAL(Status::Ok, submit(2.0F, 0.0F, 0.0F));
    engine.service();
    Stream second;
    run(second);
    TEST_ASSERT_EQUAL_UINT32(240, second.edges[0].size());
    TEST_ASSERT_TRUE(second.edges[0][0] >= FIRST_TICK);
}

void test_a_full_request_ring_rejects()
{
    engine.init(config());
    for (uint32_t i = 0; i < Motion::REQUESTS; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, submit(i % 2 == 0 ? 1.0F : 0.0F, 0.0F, 0.0F));
    }
    TEST_ASSERT_EQUAL(Status::Rejected, submit(1.0F, 0.0F, 0.0F));
    engine.service();
    TEST_ASSERT_EQUAL(Status::Ok, submit(1.0F, 0.0F, 0.0F));
}

// The motion task wakes once a millisecond, two buffers of the ring, and the longest gap between
// two passes seen on the bench was 2.0 ms, four buffers (#130). Parts are prepared up to a ring
// ahead, but the queue of parts holds 56: short parts have to last long enough for a late pass.
void runShortSegments(uint32_t fills_per_service, uint32_t total,
                      motion::IExtrusionSink* sink = nullptr, float e_mm = 0.0F)
{
    core::MachineConfig c = config();
    for (core::AxisConfig& a : c.axes) {
        a.max_accel_mm_s2 = 100'000.0F; // the speed is reached within a few segments
    }
    engine.init(c, sink);
    uint32_t sent = 0;
    Stream s;
    for (uint32_t guard = 0; (sent < total || !engine.idle()) && guard < 200'000; ++guard) {
        while (sent < total) {
            const float target[core::AXIS_COUNT] = {static_cast<float>(sent + 1) / 80.0F, 0.0F,
                                                    0.0F};
            if (engine.submit(target, e_mm, 500.0F) != Status::Ok) {
                break;
            }
            ++sent;
        }
        engine.service();
        for (uint32_t i = 0; i < fills_per_service; ++i) {
            engine.fill(buffer.data());
            s.take(buffer);
        }
        TEST_ASSERT_FALSE(engine.starved());
    }
    TEST_ASSERT_TRUE(engine.idle());
    TEST_ASSERT_EQUAL_UINT32(total, s.edges[0].size());
}

void test_short_segments_at_full_speed_do_not_starve_the_stream()
{
    runShortSegments(2, 4000); // a pass every millisecond
}

void test_short_segments_at_full_speed_survive_a_pass_two_milliseconds_late()
{
    runShortSegments(4, 4000);
}

// 56 parts of 71 us last 4.0 ms: a pass seven buffers (3.6 ms) after the last is still in time.
void test_short_segments_at_full_speed_survive_a_pass_3_6_milliseconds_late()
{
    runShortSegments(7, 4000);
}

void test_short_segments_with_e_survive_a_pass_3_6_milliseconds_late()
{
    Recorder r;
    runShortSegments(7, 4000, &r, 0.0125F); // one step of E in each segment
    TEST_ASSERT_EQUAL_UINT32(4000, r.ticks.size());
}

// A sink that takes nothing fills the list of parts with E; the brake still has its place in it.
void test_a_pause_with_a_full_sink_still_brakes()
{
    Recorder r;
    r.full = true;
    // First, how far the stream goes before the full list starves it.
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(500.0F, 25.0F));
    Stream alone;
    while (!engine.starved()) {
        turn(alone);
    }
    // Then a pause in the last part that was prepared, 4 mm before that end.
    const size_t end = alone.edges[0].size();
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, feed(500.0F, 25.0F));
    Stream s;
    while (s.edges[0].size() < end - 4U * 80U) {
        turn(s);
        TEST_ASSERT_FALSE(engine.starved());
    }
    engine.pause();
    for (uint32_t i = 0; i < 10'000 && engine.pauseState() == PauseState::Braking; ++i) {
        turn(s);
    }
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    TEST_ASSERT_FALSE(engine.starved());
    const size_t n = s.edges[0].size();
    TEST_ASSERT_TRUE(s.edges[0][n - 1] - s.edges[0][n - 2] > 1000); // 250 at full speed
}

// A path of parts of 0.1 mm with E, up to 100 mm/s. The sink stops taking 95 turns before the
// pause, with near all the parts kept for a stream that moves, and takes again once the brake has
// ended.
void runLongBrake(float accel, uint32_t brake_parts)
{
    constexpr uint32_t TOTAL = 600;
    Recorder r;
    engine.init(config(), &r);
    TEST_ASSERT_EQUAL(Status::Ok, engine.setLimits(0.0F, accel));
    Stream s;
    uint32_t sent = 0;
    const auto step = [&] {
        while (sent < TOTAL && feed(static_cast<float>(sent + 1U) * 0.1F, 0.0125F) == Status::Ok) {
            ++sent;
        }
        turn(s);
    };
    while (s.edges[0].size() < 2000U) {
        step();
    }
    r.full = true;
    for (uint32_t i = 0; i < 95; ++i) {
        step();
    }
    TEST_ASSERT_FALSE(engine.starved());
    const size_t moving = s.edges[0].size();
    engine.pause();
    for (uint32_t i = 0; i < 2'000 && engine.pauseState() == PauseState::Braking; ++i) {
        step();
    }
    TEST_ASSERT_FALSE(engine.starved());
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    const size_t n = s.edges[0].size();
    TEST_ASSERT_TRUE(n - moving >= brake_parts * 8U);
    TEST_ASSERT_TRUE(s.edges[0][n - 1] - s.edges[0][n - 2] > 1000); // 250 at full speed
    r.full = false;
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    for (uint32_t i = 0; i < 100'000 && (sent < TOTAL || !engine.idle()); ++i) {
        step();
    }
    TEST_ASSERT_TRUE(engine.idle());
    TEST_ASSERT_FALSE(engine.starved());
    TEST_ASSERT_EQUAL_UINT32(TOTAL * 8U, s.edges[0].size());
    TEST_ASSERT_EQUAL_UINT32(TOTAL, r.ticks.size());
}

void test_a_brake_of_many_parts_with_a_full_sink_runs_to_its_end()
{
    runLongBrake(2000.0F, 20);
    runLongBrake(200.0F, 200); // most of what the planner holds
}

void test_no_allocation_in_service_or_fill()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 10.0F, 0.0F));
    heap_trap::reset();
    heap_trap::arm();
    for (uint32_t i = 0; i < 1000; ++i) {
        if (i == 300) {
            engine.pause();
        }
        if (i == 600) {
            (void)engine.resume();
        }
        engine.service();
        engine.fill(buffer.data());
    }
    heap_trap::disarm();
    TEST_ASSERT_EQUAL_UINT32(0, heap_trap::violations());
}

namespace
{

// X 10 mm is 800 steps. Turns until the fan is `duty` and says how far X had come by then.
size_t stepsWhenFanIs(Stream& s, uint8_t duty)
{
    for (uint32_t i = 0; i < 20'000 && engine.fan() != duty; ++i) {
        turn(s);
    }
    TEST_ASSERT_EQUAL_UINT8(duty, engine.fan());
    return s.edges[0].size();
}

void test_a_fan_asked_at_rest_is_published_at_once()
{
    engine.init(config());
    TEST_ASSERT_EQUAL_UINT8(0, engine.fan());
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(200));
    engine.service();
    TEST_ASSERT_EQUAL_UINT8(200, engine.fan());
}

void test_a_fan_takes_effect_with_the_move_it_precedes()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(255));
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 0.0F, 0.0F));
    Stream s;
    const size_t at = stepsWhenFanIs(s, 255);
    TEST_ASSERT_INT_WITHIN(80, 800, static_cast<int>(at));
}

void test_a_fan_asked_after_the_last_move_waits_for_its_end()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(90));
    Stream s;
    TEST_ASSERT_TRUE(stepsWhenFanIs(s, 90) >= 720);
}

void test_a_fan_asked_during_a_pause_acts_and_the_held_moves_keep_theirs()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(10));
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(99));
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 0.0F, 0.0F));
    Stream s;
    pauseAfter(s, 100);
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    TEST_ASSERT_EQUAL_UINT8(10, engine.fan()); // not the value of a move still to be played
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(50));
    turn(s);
    TEST_ASSERT_EQUAL_UINT8(50, engine.fan());
    TEST_ASSERT_EQUAL(Status::Ok, engine.resume());
    TEST_ASSERT_INT_WITHIN(80, 800, static_cast<int>(stepsWhenFanIs(s, 99)));
}

// A pause script sends M25 and M106 in one pass: the request is taken while the move still brakes.
void test_a_fan_asked_right_after_a_pause_acts()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(200));
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    Stream s;
    for (uint32_t i = 0; i < 100; ++i) {
        turn(s);
    }
    engine.pause();
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(0));
    for (uint32_t i = 0; i < 10'000 && engine.pauseState() == PauseState::Braking; ++i) {
        turn(s);
    }
    TEST_ASSERT_TRUE(engine.pauseState() == PauseState::Held);
    TEST_ASSERT_EQUAL_UINT8(0, engine.fan());
}

// What a restart drops is not played, and what was last asked stands.
void test_a_restart_publishes_what_was_last_asked()
{
    engine.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, submit(10.0F, 0.0F, 0.0F));
    TEST_ASSERT_EQUAL(Status::Ok, engine.setFan(77));
    TEST_ASSERT_EQUAL(Status::Ok, submit(20.0F, 0.0F, 0.0F));
    Stream s;
    pauseAfter(s, 100);
    engine.restart();
    engine.service();
    TEST_ASSERT_EQUAL_UINT8(77, engine.fan());
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_restart_aborts_the_sink);
    RUN_TEST(test_three_axis_move_emits_every_step);
    RUN_TEST(test_edges_follow_the_ideal_over_a_path);
    RUN_TEST(test_edges_follow_the_ideal_on_a_helix);
    RUN_TEST(test_edges_follow_the_ideal_on_reversals_of_all_three_axes);
    RUN_TEST(test_edges_follow_the_ideal_on_moves_near_one_step);
    RUN_TEST(test_edges_follow_the_ideal_on_long_diagonals_at_speed);
    RUN_TEST(test_dir_changes_4_ticks_before_and_after);
    RUN_TEST(test_an_inverted_axis_drives_the_direction_line_the_other_way);
    RUN_TEST(test_several_dir_changes_in_one_buffer);
    RUN_TEST(test_the_first_64_buffers_are_empty);
    RUN_TEST(test_starved_when_service_stops_mid_move);
    RUN_TEST(test_idle_after_drain_only);
    RUN_TEST(test_a_restart_keeps_the_position);
    RUN_TEST(test_a_full_request_ring_rejects);
    RUN_TEST(test_short_segments_at_full_speed_do_not_starve_the_stream);
    RUN_TEST(test_short_segments_at_full_speed_survive_a_pass_two_milliseconds_late);
    RUN_TEST(test_short_segments_at_full_speed_survive_a_pass_3_6_milliseconds_late);
    RUN_TEST(test_e_of_a_move_reaches_the_sink_with_its_exact_count);
    RUN_TEST(test_e_alone_keeps_the_stream_busy_until_it_is_played);
    RUN_TEST(test_a_pause_and_resume_keep_the_e_count);
    RUN_TEST(test_an_advance_leads_in_the_cruise_and_ends_on_the_exact_count);
    RUN_TEST(test_an_advance_of_zero_leaves_the_times_of_e_as_they_were);
    RUN_TEST(test_an_advance_through_a_travel_and_a_retraction_keeps_the_count);
    RUN_TEST(test_an_advance_keeps_the_count_through_pauses);
    RUN_TEST(test_an_advance_set_on_the_way_and_over_many_moves_keeps_the_count);
    RUN_TEST(test_a_pause_at_the_hand_over_to_the_advance_keeps_the_count);
    RUN_TEST(test_the_hand_over_to_the_advance_leaves_no_hole_in_e);
    RUN_TEST(test_a_full_sink_loses_no_step);
    RUN_TEST(test_a_restart_drops_what_was_not_pushed);
    RUN_TEST(test_no_sink_still_moves);
    RUN_TEST(test_short_segments_with_e_survive_a_pass_3_6_milliseconds_late);
    RUN_TEST(test_a_pause_with_a_full_sink_still_brakes);
    RUN_TEST(test_a_brake_of_many_parts_with_a_full_sink_runs_to_its_end);
    RUN_TEST(test_no_allocation_in_service_or_fill);
    RUN_TEST(test_pause_holds_and_resume_keeps_the_count);
    RUN_TEST(test_the_step_count_equals_the_pulses_of_the_stream);
    RUN_TEST(test_pause_brakes_within_the_ring_and_the_acceleration);
    RUN_TEST(test_pause_at_random_points_of_a_path);
    RUN_TEST(test_pause_among_reversals);
    RUN_TEST(test_pause_near_the_end_finishes);
    RUN_TEST(test_moves_queued_while_paused_follow);
    RUN_TEST(test_restart_drops_a_held_move);
    RUN_TEST(test_a_pause_before_the_first_part_keeps_the_lead);
    RUN_TEST(test_ready_waits_for_a_pause_to_be_carried_out);
    RUN_TEST(test_requests_between_two_turns_of_the_motion_task);
    RUN_TEST(test_a_fan_asked_at_rest_is_published_at_once);
    RUN_TEST(test_a_fan_takes_effect_with_the_move_it_precedes);
    RUN_TEST(test_a_fan_asked_after_the_last_move_waits_for_its_end);
    RUN_TEST(test_a_fan_asked_during_a_pause_acts_and_the_held_moves_keep_theirs);
    RUN_TEST(test_a_restart_publishes_what_was_last_asked);
    RUN_TEST(test_a_fan_asked_right_after_a_pause_acts);
    return UNITY_END();
}
