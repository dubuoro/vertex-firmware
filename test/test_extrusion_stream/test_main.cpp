#include <cstdint>
#include <unity.h>
#include <vector>

#include "../../targets/host/platform/AssertFailed.hpp"
#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/app/ExtrusionStream.hpp"
#include "vertex/proto/StepSegments.hpp"

using namespace vertex;
using core::Status;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint64_t FIRST = 40'000; // stream tick of the first step
constexpr uint64_t START = 5'000'000;
constexpr uint32_t PASS_TICKS = 2'000; // 1 ms

struct Got
{
    core::Tick at;
    hal::CanFrame frame;
};

struct Rig
{
    host::FakeTickSource clock;
    host::VirtualCanBus bus;
    app::ExtrusionStream stream;
    std::vector<Got> got;

    Rig() { clock.advance(core::Ticks(START)); }

    void run(uint32_t ms)
    {
        for (uint32_t i = 0; i < ms; ++i) {
            stream.poll(clock.now(), bus.a());
            hal::CanFrame frame;
            while (bus.b().receive(frame)) {
                got.push_back({clock.now(), frame});
            }
            clock.advance(core::Ticks(PASS_TICKS));
        }
    }
};

// `count` steps from `from`, `apart` ticks apart, pushed in batches.
void push(Rig& rig, uint64_t from, uint64_t apart, uint32_t count, int8_t dir = 1)
{
    uint64_t batch[32];
    for (uint32_t done = 0; done < count;) {
        uint32_t n = 0;
        for (; n < 32 && done < count; ++n, ++done) {
            batch[n] = from + apart * done;
        }
        TEST_ASSERT_EQUAL(Status::Ok, rig.stream.push(batch, n, dir));
    }
}

// What a toolhead plays of the frames: main board ticks, from START on, as stream ticks.
struct Played
{
    std::vector<uint64_t> ticks;
    std::vector<int8_t> dirs;
    std::vector<uint64_t> anchors;
    uint32_t ends = 0;
};

Played play(const std::vector<Got>& got, uint64_t start = START)
{
    Played out;
    proto::Replay replay;
    for (const Got& g : got) {
        switch (proto::classify(g.frame)) {
        case proto::MessageType::StepAnchor:
            if (proto::anchorEnd(g.frame)) {
                ++out.ends;
                break;
            }
            replay.anchor(proto::anchorTick(g.frame) - static_cast<uint32_t>(start));
            out.anchors.push_back(replay.phase >> 16U);
            break;
        case proto::MessageType::StepSegment: {
            const proto::Segment segment = proto::segmentOf(g.frame);
            replay.load(segment);
            while (replay.left > 0) {
                out.ticks.push_back(replay.next());
                out.dirs.push_back(segment.reverse ? -1 : 1);
            }
            break;
        }
        default:
            break;
        }
    }
    return out;
}

void assertSteps(const Played& p, size_t from, uint64_t first, uint64_t apart, uint32_t count)
{
    TEST_ASSERT_TRUE(p.ticks.size() >= from + count);
    for (uint32_t i = 0; i < count; ++i) {
        TEST_ASSERT_UINT64_WITHIN(proto::STEP_TOLERANCE, first + apart * i, p.ticks[from + i]);
    }
}

void test_the_frames_play_the_pushed_steps()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 154, 96);
    rig.stream.endRun();
    rig.run(30);
    TEST_ASSERT_TRUE(rig.got.size() >= 4);
    TEST_ASSERT_TRUE(proto::classify(rig.got[0].frame) == proto::MessageType::Resume);
    TEST_ASSERT_TRUE(proto::classify(rig.got[1].frame) == proto::MessageType::StepAnchor);
    TEST_ASSERT_TRUE(proto::anchorEnd(rig.got.back().frame));
    const Played p = play(rig.got);
    TEST_ASSERT_EQUAL_size_t(96, p.ticks.size());
    assertSteps(p, 0, FIRST, 154, 96);
    TEST_ASSERT_EQUAL_UINT32(1, p.ends);
}

void test_nothing_is_sent_before_start()
{
    Rig rig;
    push(rig, FIRST, 154, 40);
    rig.run(20);
    TEST_ASSERT_EQUAL_size_t(0, rig.got.size());
    rig.stream.start(core::Tick(START));
    rig.run(20);
    assertSteps(play(rig.got), 0, FIRST, 154, 40);
}

void test_a_turn_of_direction_takes_an_anchor()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 200, 10, 1);
    push(rig, FIRST + 4'000, 200, 10, -1);
    rig.run(30);
    const Played p = play(rig.got);
    TEST_ASSERT_EQUAL_size_t(2, p.anchors.size());
    TEST_ASSERT_EQUAL_size_t(20, p.ticks.size());
    assertSteps(p, 0, FIRST, 200, 10);
    assertSteps(p, 10, FIRST + 4'000, 200, 10);
    TEST_ASSERT_EQUAL_INT8(1, p.dirs[9]);
    TEST_ASSERT_EQUAL_INT8(-1, p.dirs[10]);
}

void test_steps_far_apart_take_anchors()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 200'000, 5);
    rig.run(500);
    const Played p = play(rig.got);
    TEST_ASSERT_EQUAL_size_t(5, p.anchors.size());
    TEST_ASSERT_EQUAL_size_t(5, p.ticks.size());
    assertSteps(p, 0, FIRST, 200'000, 5);
}

void test_a_long_run_is_re_anchored_every_100_ms()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 2'000, 500); // 500 ms
    rig.run(600);
    const Played p = play(rig.got);
    TEST_ASSERT_EQUAL_size_t(500, p.ticks.size());
    assertSteps(p, 0, FIRST, 2'000, 500);
    TEST_ASSERT_TRUE(p.anchors.size() >= 5);
    for (size_t i = 1; i < p.anchors.size(); ++i) {
        TEST_ASSERT_TRUE(p.anchors[i] - p.anchors[i - 1] <= 200'000 + proto::MAX_STEP_INTERVAL);
    }
}

void test_the_heartbeat_keeps_a_quiet_run()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 154, 32);
    rig.run(60);
    TEST_ASSERT_TRUE(rig.got.size() > 5);
    for (size_t i = 1; i < rig.got.size(); ++i) {
        TEST_ASSERT_TRUE(rig.got[i].at - rig.got[i - 1].at < core::Ticks(10'001));
    }
    TEST_ASSERT_TRUE(rig.clock.now() - rig.got.back().at < core::Ticks(12'001));
    rig.stream.endRun();
    rig.run(5);
    TEST_ASSERT_TRUE(proto::anchorEnd(rig.got.back().frame));
    const size_t ended = rig.got.size();
    rig.run(60);
    TEST_ASSERT_EQUAL_size_t(ended, rig.got.size());
}

void test_a_refused_frame_leaves_in_order()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    rig.bus.cut();
    for (uint32_t i = 0; i < 8; ++i) { // a turn each: more frames than the controller holds
        push(rig, FIRST + 4'000U * i, 200, 10, i % 2 == 0 ? 1 : -1);
    }
    rig.run(30);
    rig.bus.restore();
    rig.run(30);
    const Played p = play(rig.got);
    TEST_ASSERT_EQUAL_size_t(80, p.ticks.size());
    for (uint32_t i = 0; i < 8; ++i) {
        assertSteps(p, 10U * i, FIRST + 4'000U * i, 200, 10);
    }
}

// A run dropped without its end would leave the toolhead to stop at its deadline and report it.
void test_an_aborted_run_sends_its_end()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 154, 32);
    rig.run(30);
    rig.stream.abort();
    rig.run(5);
    TEST_ASSERT_TRUE(proto::classify(rig.got.back().frame) == proto::MessageType::StepAnchor);
    TEST_ASSERT_TRUE(proto::anchorEnd(rig.got.back().frame));
}

void test_a_start_with_the_end_waiting_sends_it()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 154, 32);
    rig.run(30);
    rig.bus.cut();
    rig.run(60); // the heartbeats fill the controller
    rig.stream.endRun();
    rig.run(5);
    rig.stream.start(core::Tick(START + 1'000'000));
    rig.bus.restore();
    rig.run(10);
    TEST_ASSERT_EQUAL_UINT32(1, play(rig.got).ends);
    TEST_ASSERT_TRUE(proto::anchorEnd(rig.got.back().frame));
}

void test_a_halt_sends_nothing()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    push(rig, FIRST, 154, 32);
    rig.run(30);
    rig.stream.halt();
    const size_t sent = rig.got.size();
    rig.run(30);
    rig.stream.start(core::Tick(START + 1'000'000));
    rig.run(30);
    TEST_ASSERT_EQUAL_size_t(sent, rig.got.size());
}

void test_a_full_queue_rejects_and_still_takes_the_end()
{
    Rig rig;
    uint64_t tick = FIRST;
    uint32_t taken = 0;
    while (taken < 2 * app::ExtrusionStream::QUEUE && rig.stream.push(&tick, 1, 1) == Status::Ok) {
        ++taken;
        tick += 200;
    }
    TEST_ASSERT_EQUAL_UINT32(app::ExtrusionStream::QUEUE - 1U, taken);
    rig.stream.endRun();
    rig.stream.start(core::Tick(START));
    rig.run(60);
    const Played p = play(rig.got);
    TEST_ASSERT_EQUAL_size_t(taken, p.ticks.size());
    TEST_ASSERT_EQUAL_UINT32(1, p.ends);
}

// Every frame of steps must arrive before the first step it brings.
uint32_t assertInTime(const Rig& rig)
{
    proto::Replay replay;
    uint32_t played = 0;
    for (const Got& g : rig.got) {
        if (proto::classify(g.frame) == proto::MessageType::StepAnchor) {
            if (!proto::anchorEnd(g.frame)) {
                replay.anchor(proto::anchorTick(g.frame) - static_cast<uint32_t>(START));
            }
        } else if (proto::classify(g.frame) == proto::MessageType::StepSegment) {
            replay.load(proto::segmentOf(g.frame));
            const uint64_t first = replay.next();
            ++played;
            TEST_ASSERT_TRUE(g.at < core::Tick(START + first));
            while (replay.left > 0) {
                (void)replay.next();
                ++played;
            }
        }
    }
    return played;
}

// Runs shorter than the wait for a shared segment, one after another: no lag builds up.
void test_short_runs_one_after_another_are_not_late()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    constexpr uint64_t LEAD = 60'000; // the least, with a pressure advance (ADR 0028)
    for (uint32_t i = 0; i < 100; ++i) {
        push(rig, static_cast<uint64_t>(i) * 5 * PASS_TICKS + LEAD, 500, 4);
        rig.stream.endRun();
        rig.run(5);
    }
    rig.run(60);
    TEST_ASSERT_EQUAL_UINT32(400, assertInTime(rig));
}

// At the design rate, pushed as motion does, 34 ms ahead of the play: each frame must arrive before
// the steps it brings.
void test_the_design_rate_is_kept_up_with()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    constexpr uint64_t APART = 154;   // 13,000 steps/s
    constexpr uint64_t LEAD = 60'000; // the least, with a pressure advance (ADR 0028)
    uint64_t next = LEAD;
    for (uint32_t ms = 0; ms < 500; ++ms) {
        const uint64_t horizon = static_cast<uint64_t>(ms) * PASS_TICKS + LEAD;
        uint64_t batch[32];
        uint32_t n = 0;
        for (; n < 32 && next <= horizon; next += APART) {
            batch[n++] = next;
        }
        if (n > 0) {
            TEST_ASSERT_EQUAL(Status::Ok, rig.stream.push(batch, n, 1));
        }
        rig.run(1);
    }
    proto::Replay replay;
    uint32_t played = 0;
    for (const Got& g : rig.got) {
        if (proto::classify(g.frame) == proto::MessageType::StepAnchor) {
            replay.anchor(proto::anchorTick(g.frame) - static_cast<uint32_t>(START));
        } else if (proto::classify(g.frame) == proto::MessageType::StepSegment) {
            replay.load(proto::segmentOf(g.frame));
            const uint64_t first = replay.next();
            ++played;
            TEST_ASSERT_TRUE(core::Tick(START + first) - g.at < core::Ticks(70'000)); // not late
            while (replay.left > 0) {
                (void)replay.next();
                ++played;
            }
        }
    }
    TEST_ASSERT_TRUE(played > 6'000);
}

// The controller queues 8 frames: a backlog leaves room for the FOLLOW_UP and the hello of the
// next pass.
void test_a_backlog_does_not_take_the_whole_transmit_queue()
{
    Rig rig;
    rig.stream.start(core::Tick(START));
    for (uint32_t i = 0; i < 8; ++i) {
        push(rig, FIRST + 4'000U * i, 200, 10, i % 2 == 0 ? 1 : -1);
    }
    rig.run(1);
    TEST_ASSERT_TRUE(!rig.got.empty() && rig.got.size() <= 6);
}

void test_abort_and_halt_drop_the_rest()
{
    Rig rig;
    push(rig, FIRST, 154, 40);
    rig.stream.abort();
    rig.stream.start(core::Tick(START));
    rig.run(30);
    TEST_ASSERT_EQUAL_size_t(0, rig.got.size());

    push(rig, FIRST, 154, 40);
    rig.run(2); // taken, not yet due
    rig.stream.halt();
    rig.run(30);
    TEST_ASSERT_EQUAL_size_t(0, rig.got.size());

    const uint64_t next = rig.clock.now().count();
    rig.stream.start(core::Tick(next));
    push(rig, FIRST, 300, 40);
    rig.run(30);
    TEST_ASSERT_TRUE(proto::classify(rig.got[0].frame) == proto::MessageType::Resume);
    const Played p = play(rig.got, next);
    TEST_ASSERT_EQUAL_size_t(40, p.ticks.size());
    assertSteps(p, 0, FIRST, 300, 40);
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_frames_play_the_pushed_steps);
    RUN_TEST(test_nothing_is_sent_before_start);
    RUN_TEST(test_a_turn_of_direction_takes_an_anchor);
    RUN_TEST(test_steps_far_apart_take_anchors);
    RUN_TEST(test_a_long_run_is_re_anchored_every_100_ms);
    RUN_TEST(test_the_heartbeat_keeps_a_quiet_run);
    RUN_TEST(test_a_refused_frame_leaves_in_order);
    RUN_TEST(test_an_aborted_run_sends_its_end);
    RUN_TEST(test_a_start_with_the_end_waiting_sends_it);
    RUN_TEST(test_a_halt_sends_nothing);
    RUN_TEST(test_a_full_queue_rejects_and_still_takes_the_end);
    RUN_TEST(test_short_runs_one_after_another_are_not_late);
    RUN_TEST(test_the_design_rate_is_kept_up_with);
    RUN_TEST(test_a_backlog_does_not_take_the_whole_transmit_queue);
    RUN_TEST(test_abort_and_halt_drop_the_rest);
    return UNITY_END();
}
