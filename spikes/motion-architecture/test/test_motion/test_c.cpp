// Question C (#32): abort at an arbitrary tick, position recovery, and the homing overshoot.
#include <cmath>

#include "harness.h"

namespace vertex::spike
{

namespace
{

void setupMove(const ModelConfig& cfg, float x, float y, float z, float feed)
{
    MotionModel& m = sharedModel();
    m.init(cfg);
    const float t[AXES] = {x, y, z};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok),
                      static_cast<int>(m.planner.addMove(t, 0.0F, feed)));
    m.prime();
}

struct AbortResult
{
    Tick cut = 0;
    Tick extension = 0;
    bool ok = true;
};

/// Aborts at `at` after stepping the ring to `buffers` finished buffers, and checks that the
/// reported position is what the emitted bytes contain and what the reference stream had up to
/// the cut.
AbortResult abortTrial(const ModelConfig& cfg, uint64_t buffers, Tick at, const Decoded& ref)
{
    setupMove(cfg, 100.0F, 60.0F, 20.0F, 100.0F);
    MotionModel& m = sharedModel();
    for (uint64_t i = 0; i < buffers; ++i) {
        m.step();
    }
    AbortResult r;
    const Tick eff = at < m.playTick() ? m.playTick() : at;
    r.cut = m.abort(at);
    r.extension = r.cut - eff;
    const StreamCounts reported = m.sink.totalCounts();
    const Decoded d = decodeStream(m.sink.record(), m.sink.recordedBytes());
    r.ok = m.sink.recordedBytes() == r.cut && !d.ends_high && d.bad_width == 0;
    if (r.cut > 0) {
        const uint8_t last = m.sink.record()[r.cut - 1];
        r.ok = r.ok && (last & 0x07U) == 0;
    }
    for (int a = 0; a < AXES && r.ok; ++a) {
        uint64_t ref_before = 0;
        for (Tick e : ref.edges[a]) {
            if (e < r.cut) {
                ++ref_before;
            }
        }
        r.ok = reported.edges[a] == d.edges[a].size() && reported.pos[a] == d.pos[a] &&
               ref_before == reported.edges[a];
    }
    return r;
}

}  // namespace

void testCAbortPosition()
{
    ModelConfig cfg;
    cfg.mode = FillMode::Float;
    // Reference stream of the same move, fully rendered.
    std::vector<Move> mv;
    mv.push_back(Move{100.0F, 60.0F, 20.0F, 0.0F, 100.0F});
    const RunOut ref = runScenario(cfg, mv);
    TEST_ASSERT_TRUE(ref.finished);
    const Tick last = ref.d.last_edge_any;

    int trials = 0;
    int bad = 0;
    int mid_pulse = 0;
    Tick max_ext = 0;
    Tick ext_by_phase[5] = {};
    // Every abort tick that falls inside a pulse (offsets 1 to 3 after a rising edge), a tick on
    // the rising edge itself and one at the falling edge, for a spread of edges on every axis.
    Rng rng(777U);
    for (int a = 0; a < AXES; ++a) {
        const size_t n = ref.d.edges[a].size();
        for (int i = 0; i < 120; ++i) {
            const Tick e = ref.d.edges[a][rng.below(static_cast<uint32_t>(n))];
            for (Tick off = 0; off <= 4; ++off) {
                const uint64_t buffers = e / BUF_BYTES > 5 ? e / BUF_BYTES - 5 : 0;
                const AbortResult r = abortTrial(cfg, buffers, e + off, ref.d);
                ++trials;
                bad += r.ok ? 0 : 1;
                mid_pulse += (off >= 1 && off <= 3) ? 1 : 0;
                max_ext = r.extension > max_ext ? r.extension : max_ext;
                ext_by_phase[off] = r.extension > ext_by_phase[off] ? r.extension : ext_by_phase[off];
            }
        }
    }
    // Random ticks over the whole move, and a few at the very start and end.
    for (int i = 0; i < 700; ++i) {
        const Tick at = rng.next() % (last + 1);
        const uint64_t buffers = at / BUF_BYTES > 5 ? at / BUF_BYTES - 5 : 0;
        const AbortResult r = abortTrial(cfg, buffers, at, ref.d);
        ++trials;
        bad += r.ok ? 0 : 1;
        max_ext = r.extension > max_ext ? r.extension : max_ext;
    }
    MEASURE("C abort: %d trials (%d inside a pulse), %d where position or the STEP-low rule failed",
            trials, mid_pulse, bad);
    MEASURE("C abort: largest extension to finish a pulse %llu ticks (%.2f us); worst by offset after "
            "the rising edge 0/1/2/3/4: %llu/%llu/%llu/%llu/%llu ticks",
            static_cast<unsigned long long>(max_ext), ticksToUs(static_cast<double>(max_ext)),
            static_cast<unsigned long long>(ext_by_phase[0]),
            static_cast<unsigned long long>(ext_by_phase[1]),
            static_cast<unsigned long long>(ext_by_phase[2]),
            static_cast<unsigned long long>(ext_by_phase[3]),
            static_cast<unsigned long long>(ext_by_phase[4]));
    TEST_ASSERT_EQUAL_INT(0, bad);
    // Pulses of different axes can overlap, so the wait is bounded by the overlap chain, not by
    // one pulse: two overlapping pulses at most in this move.
    TEST_ASSERT_TRUE(max_ext <= 2 * PULSE_TICKS);
}

namespace
{

/// Rising edges of the X lane in the first `tick` bytes of the recording (the ring no longer
/// holds a buffer that finished long ago, so the recording is the reference for the past).
uint64_t xEdgesBefore(const uint8_t* rec, Tick tick)
{
    uint64_t n = 0;
    uint8_t prev = 0;
    for (Tick i = 0; i < tick; ++i) {
        if ((rec[i] & 1U) != 0 && (prev & 1U) == 0) {
            ++n;
        }
        prev = rec[i];
    }
    return n;
}

struct Over
{
    double max_steps = 0.0;
    double sum_steps = 0.0;
    int n = 0;
    void add(double s)
    {
        max_steps = s > max_steps ? s : max_steps;
        sum_steps += s;
        ++n;
    }
    double mean() const { return n ? sum_steps / n : 0.0; }
};

}  // namespace

void testCHoming()
{
    const float speeds[3] = {10.0F, 25.0F, 50.0F};
    const size_t depths[7] = {64, 32, 16, 8, 4, 2, 1};
    constexpr Tick LATENCY = 200;  // 100 us from the trigger to the firmware acting on it
    for (float v : speeds) {
        const double steps_per_s = static_cast<double>(v) * static_cast<double>(STEPS_PER_MM);
        for (size_t depth : depths) {
            ModelConfig cfg;
            cfg.mode = FillMode::Float;
            cfg.ring_depth = depth;
            Over run_out;
            Over run_out_decel;
            Over abort_o;
            Rng rng(4242U);
            for (int trial = 0; trial < 24; ++trial) {
                const Tick p_trigger = 400000U + rng.below(600000U);
                const Tick p_react = p_trigger + LATENCY;
                const uint64_t buffers = p_react / BUF_BYTES;

                // (i) the ring runs out: nothing is recalled, the stream just ends at its head.
                setupMove(cfg, 150.0F, 0.0F, 0.0F, v);
                MotionModel& m = sharedModel();
                for (uint64_t i = 0; i < buffers; ++i) {
                    m.step();
                }
                StreamCounts at_h;
                const uint64_t at_p = xEdgesBefore(m.sink.record(), p_trigger);
                TEST_ASSERT_TRUE(m.sink.countsAt(m.holdTick(), at_h));
                run_out.add(static_cast<double>(at_h.edges[0] - at_p));

                // (i') the same, then a controlled deceleration from the head of the ring.
                PauseReport rep;
                TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.pause(&rep)));
                size_t guard = 0;
                while (!m.generator.stopped() && guard++ < 20000) {
                    m.step();
                }
                run_out_decel.add(
                    static_cast<double>(m.sink.totalCounts().edges[0] - at_p));

                // (ii) immediate abort at the reaction tick.
                setupMove(cfg, 150.0F, 0.0F, 0.0F, v);
                for (uint64_t i = 0; i < buffers; ++i) {
                    m.step();
                }
                (void)m.abort(p_react);
                const StreamCounts reported = m.sink.totalCounts();
                const Decoded d = decodeStream(m.sink.record(), m.sink.recordedBytes());
                TEST_ASSERT_EQUAL_UINT64(d.edges[0].size(), reported.edges[0]);
                TEST_ASSERT_EQUAL_INT64(d.pos[0], reported.pos[0]);
                abort_o.add(static_cast<double>(reported.edges[0] - at_p));
            }
            const double mm = 1.0 / static_cast<double>(STEPS_PER_MM);
            MEASURE("C homing %4.0f mm/s (%5.0f steps/s), ring %2zu buffers (%6.2f ms): "
                    "(i) run out: max %6.1f steps (%.3f mm) mean %6.1f | (i') run out + decel at "
                    "5000: max %6.1f steps (%.3f mm) | (ii) abort at +100 us: max %4.1f steps "
                    "(%.4f mm) mean %.2f",
                    static_cast<double>(v), steps_per_s, depth,
                    static_cast<double>(depth) * BUF_BYTES * 1000.0 / TICK_HZ, run_out.max_steps,
                    run_out.max_steps * mm, run_out.mean(), run_out_decel.max_steps,
                    run_out_decel.max_steps * mm, abort_o.max_steps, abort_o.max_steps * mm,
                    abort_o.mean());
        }
    }
}

/// Sweep for the homing mode of #32: run out of a short ring, then a controlled deceleration at a
/// homing rate that may be higher than the print acceleration. Host model only; whether a short
/// ring is refilled in time under load is not modelled here.
void testCHomingSweep()
{
    const float speeds[3] = {10.0F, 25.0F, 50.0F};
    const size_t depths[5] = {16, 8, 4, 2, 1};
    const float decels[3] = {5000.0F, 10000.0F, 20000.0F};
    constexpr Tick LATENCY = 200;
    for (float v : speeds) {
        for (size_t depth : depths) {
            for (float decel : decels) {
                ModelConfig cfg;
                cfg.mode = FillMode::Float;
                cfg.ring_depth = depth;
                cfg.pause_decel = decel;
                Over over;
                Rng rng(4242U);
                for (int trial = 0; trial < 24; ++trial) {
                    const Tick p_trigger = 400000U + rng.below(600000U);
                    const uint64_t buffers = (p_trigger + LATENCY) / BUF_BYTES;
                    setupMove(cfg, 150.0F, 0.0F, 0.0F, v);
                    MotionModel& m = sharedModel();
                    for (uint64_t i = 0; i < buffers; ++i) {
                        m.step();
                    }
                    const uint64_t at_p = xEdgesBefore(m.sink.record(), p_trigger);
                    PauseReport rep;
                    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok),
                                      static_cast<int>(m.pause(&rep)));
                    size_t guard = 0;
                    while (!m.generator.stopped() && guard++ < 20000) {
                        m.step();
                    }
                    TEST_ASSERT_TRUE(m.generator.stopped());
                    over.add(static_cast<double>(m.sink.totalCounts().edges[0] - at_p));
                }
                MEASURE("C homing sweep %4.0f mm/s, ring %2zu (%5.2f ms), decel %6.0f mm/s^2: "
                        "run out + decel max %6.1f steps (%.3f mm) mean %6.1f",
                        static_cast<double>(v), depth,
                        static_cast<double>(depth) * BUF_BYTES * 1000.0 / TICK_HZ,
                        static_cast<double>(decel), over.max_steps,
                        over.max_steps / static_cast<double>(STEPS_PER_MM), over.mean());
            }
        }
    }
}

}  // namespace vertex::spike
