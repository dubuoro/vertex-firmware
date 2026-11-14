// Question G (#48, #53): a failed pause or resume changes nothing, and a stream continues
// correctly after an abort.
#include "harness.h"

namespace vertex::spike
{

namespace
{
// Alternating 1 mm moves along X: short blocks, so the planner fills up.
Status addZigzag(MotionModel& m, int i)
{
    const float t[AXES] = {(i % 2) != 0 ? 0.0F : 1.0F, 0.0F, 0.0F};
    return m.planner.addMove(t, 0.0F, 100.0F);
}
}  // namespace

void testGPauseWithFullPlanner()
{
    MotionModel& m = sharedModel();
    ModelConfig cfg;
    m.init(cfg);
    int n = 0;
    while (addZigzag(m, n) == Status::Ok) {
        ++n;
    }
    TEST_ASSERT_EQUAL_UINT32(Planner::MAX_DEPTH, m.planner.size());
    m.prime();
    while (addZigzag(m, n) == Status::Ok) {
        ++n;
    }
    // Parts loaded ahead plus a full planner: the most pause ever has to hold.
    PauseReport rep;
    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.pause(&rep)));
    TEST_ASSERT_TRUE(rep.held_blocks <= Planner::CAPACITY);
    size_t guard = 0;
    while (!m.generator.stopped() && guard++ < 20000) {
        m.step();
    }
    // The places the held blocks will need are not given away while paused.
    while (addZigzag(m, n) == Status::Ok) {
        ++n;
    }
    TEST_ASSERT_EQUAL_UINT32(Planner::CAPACITY, m.planner.size() + rep.held_blocks);
    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.resume()));
    // Whatever was added before the pause is still the whole path.
    const int32_t end_x = m.planner.positionSteps()[0];
    TEST_ASSERT_TRUE(m.runUntilIdle(200000));
    m.run(RING_BUFS);
    TEST_ASSERT_EQUAL_INT64(end_x, m.sink.totalCounts().pos[0]);
}

void testGAbortContinue()
{
    MotionModel& m = sharedModel();
    ModelConfig cfg;
    m.init(cfg);
    const float far[AXES] = {100.0F, 0.0F, 0.0F};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.planner.addMove(far, 0.0F, 100.0F)));
    m.prime();
    m.run(300);
    (void)m.abort(m.playTick() + 5);
    const int64_t stopped_x = m.sink.totalCounts().pos[0];
    TEST_ASSERT_TRUE(stopped_x > 0 && stopped_x < 100 * 80);
    (void)m.restartAfterAbort();
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(stopped_x), m.planner.positionSteps()[0]);

    const float back[AXES] = {50.0F, 0.0F, 0.0F};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.planner.addMove(back, 0.0F, 100.0F)));
    m.prime();
    TEST_ASSERT_TRUE(m.runUntilIdle(100000));
    m.run(RING_BUFS);  // let the last buffers reach the sink
    const Decoded d = decodeStream(m.sink.record(), m.sink.recordedBytes());
    TEST_ASSERT_EQUAL_INT64(50 * 80, m.sink.totalCounts().pos[0]);
    TEST_ASSERT_EQUAL_INT64(50 * 80, d.pos[0]);
    TEST_ASSERT_FALSE(d.ends_high);
    TEST_ASSERT_EQUAL_UINT32(0, d.bad_width);
    TEST_ASSERT_EQUAL_UINT32(0, d.dir_setup_violations);
    TEST_ASSERT_EQUAL_UINT32(0, d.dir_hold_violations);
}

// #57: each sink keeps its own recording.
void testGTwoSinks()
{
    static RingSink a;
    static RingSink b;
    a.init(4);
    b.init(4);
    uint8_t buf_a[BUF_BYTES];
    uint8_t buf_b[BUF_BYTES];
    for (size_t i = 0; i < BUF_BYTES; ++i) {
        buf_a[i] = 0x00;
        buf_b[i] = 0x08;  // DIR of X high, no STEP
    }
    a.commit(buf_a, BUF_BYTES);
    b.commit(buf_b, BUF_BYTES);
    a.commit(buf_a, BUF_BYTES);
    TEST_ASSERT_TRUE(a.record() != b.record());
    TEST_ASSERT_EQUAL_UINT32(2 * BUF_BYTES, a.recordedBytes());
    TEST_ASSERT_EQUAL_UINT32(BUF_BYTES, b.recordedBytes());
    TEST_ASSERT_EQUAL_UINT8(0x00, a.record()[0]);
    TEST_ASSERT_EQUAL_UINT8(0x08, b.record()[0]);
    TEST_ASSERT_EQUAL_UINT8(0x08, b.record()[BUF_BYTES - 1]);
}

// #54: the cut never lands inside a pulse, also where the pulse straddles the DMA position of a
// full ring or the end of the committed data.
void testGAbortAtRingBoundaries()
{
    MotionModel& m = sharedModel();
    ModelConfig cfg;
    int at_played = 0;
    int at_end = 0;
    for (uint64_t buffers = RING_BUFS; buffers < RING_BUFS + 400 && (at_played < 3 || at_end < 3);
         ++buffers) {
        for (int where = 0; where < 2; ++where) {
            m.init(cfg);
            const float t[AXES] = {100.0F, 60.0F, 20.0F};
            TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok),
                              static_cast<int>(m.planner.addMove(t, 0.0F, 400.0F)));
            m.prime();
            m.run(buffers - RING_BUFS);
            const Tick tick = where == 0 ? m.playTick() : m.holdTick();
            if ((m.sink.record()[tick - 1] & 0x07U) == 0) {
                continue;  // no pulse straddles this boundary
            }
            ++(where == 0 ? at_played : at_end);
            const Tick cut = m.abort(tick);
            const Decoded d = decodeStream(m.sink.record(), m.sink.recordedBytes());
            TEST_ASSERT_EQUAL_UINT32(cut, m.sink.recordedBytes());
            TEST_ASSERT_TRUE(cut == 0 || (m.sink.record()[cut - 1] & 0x07U) == 0);
            TEST_ASSERT_FALSE(d.ends_high);
            TEST_ASSERT_EQUAL_UINT32(0, d.bad_width);
            for (int a = 0; a < AXES; ++a) {
                TEST_ASSERT_EQUAL_UINT64(d.edges[a].size(), m.sink.totalCounts().edges[a]);
                TEST_ASSERT_EQUAL_INT64(d.pos[a], m.sink.totalCounts().pos[a]);
            }
        }
    }
    MEASURE("G abort: %d cuts at the DMA position and %d at the end of the committed data, "
            "each with a pulse straddling it",
            at_played, at_end);
    TEST_ASSERT_TRUE(at_played >= 3);
    TEST_ASSERT_TRUE(at_end >= 3);
}

}  // namespace vertex::spike
