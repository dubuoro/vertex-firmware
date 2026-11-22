// Question H (#63): how many parts the generator window needs. One-step blocks (the shortest the
// machine can plan) in one direction, so the planner lets the speed climb to the rate limit as
// far as the queue allows, with the queue kept full while the ring drains.
#include "harness.h"

namespace vertex::spike
{

namespace
{
struct WindowRun
{
    size_t window_max = 0;
    uint32_t overflows = 0;
    uint32_t late = 0;
    uint32_t spacing = 0;
    uint64_t stall_ticks = 0;
    double peak_rate = 0.0;  // steps/s on the fastest axis
    int64_t expected[AXES] = {};
    int64_t got[AXES] = {};
    uint32_t bad_width = 0;
};

// `axes` axes move, each one step per block, so the block's rate is the axis rate.
WindowRun runShortBlocks(float accel, int axes)
{
    MotionModel& m = sharedModel();
    ModelConfig cfg;
    cfg.planner.accel = accel;
    m.init(cfg);
    const float mm = 1.0F / STEPS_PER_MM;
    int64_t n = 0;
    auto topUp = [&]() {
        for (;;) {
            const float v = static_cast<float>(n + 1) * mm;
            const float t[AXES] = {v, axes > 1 ? v : 0.0F, axes > 2 ? v : 0.0F};
            if (m.planner.addMove(t, 0.0F, 1000.0F) != Status::Ok) {
                return;
            }
            ++n;
        }
    };
    topUp();
    m.prime();
    // The ring takes 64 buffers before the first top-up and a fast run empties the queue first:
    // the wait that follows is the test's, not the window's, so the stall is counted from the
    // second buffer on.
    uint64_t stall_before = 0;
    for (int i = 0; i < 2500; ++i) {
        topUp();
        m.step();
        if (i == 0) {
            stall_before = m.generator.windowStallTicks();
        }
    }
    TEST_ASSERT_TRUE(m.runUntilIdle(200000));
    m.run(RING_BUFS);
    WindowRun r;
    r.window_max = m.generator.windowMax();
    r.overflows = m.generator.windowOverflows();
    r.late = m.generator.lateSteps();
    r.spacing = m.generator.spacingViolations();
    r.stall_ticks = m.generator.windowStallTicks() - stall_before;
    const Decoded d = decodeStream(m.sink.record(), m.sink.recordedBytes());
    r.bad_width = d.bad_width;
    for (int a = 0; a < AXES; ++a) {
        r.expected[a] = m.planner.positionSteps()[a];
        r.got[a] = d.pos[a];
    }
    if (d.min_gap_ticks != 0xFFFFFFFFU) {
        r.peak_rate = static_cast<double>(TICK_HZ) / static_cast<double>(d.min_gap_ticks);
    }
    return r;
}
}  // namespace

void testHWindowParts()
{
    const float accels[] = {5000.0F, 20000.0F, 100000.0F};
    for (const float accel : accels) {
        for (int axes = 1; axes <= 3; axes += 2) {
            const WindowRun r = runShortBlocks(accel, axes);
            MEASURE("H window %u parts: accel %.0f, %d axes, parts in window max %u, overflows %u, late %u, "
                    "spacing %u, stalled %.1f ms, peak %.0f steps/s, steps %lld of %lld",
                    static_cast<unsigned>(WINDOW_PARTS), static_cast<double>(accel), axes,
                    static_cast<unsigned>(r.window_max), r.overflows, r.late, r.spacing, ticksToUs(static_cast<double>(r.stall_ticks)) / 1000.0, r.peak_rate,
                    static_cast<long long>(r.got[0]), static_cast<long long>(r.expected[0]));
            // Whatever the window, the stream carries every step, none late: a window that is too
            // small delays the motion (the stall) and does not drop or misplace steps.
            TEST_ASSERT_EQUAL_UINT32(0, r.bad_width);
            TEST_ASSERT_EQUAL_UINT32(0, r.late);
            TEST_ASSERT_EQUAL_UINT32(0, r.spacing);
            for (int a = 0; a < AXES; ++a) {
                TEST_ASSERT_EQUAL_INT64(r.expected[a], r.got[a]);
            }
            if (accel <= 20000.0F && WINDOW_PARTS >= 16) {
                TEST_ASSERT_EQUAL_UINT32(0, r.overflows);
                TEST_ASSERT_EQUAL_UINT64(0, r.stall_ticks);
            }
        }
    }
}

}  // namespace vertex::spike
