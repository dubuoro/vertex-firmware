// Question B (#20 criterion 4): pause with a controlled deceleration, hold, resume.
#include <array>
#include <cmath>

#include "harness.h"

namespace vertex::spike
{

namespace
{

struct Stats
{
    double max_total_ms = 0.0;
    double max_committed_ms = 0.0;
    double max_decel_ms = 0.0;
    double max_total_mm = 0.0;
    double max_committed_mm = 0.0;
    double max_decel_mm = 0.0;
    double max_speed = 0.0;
    double sum_total_ms = 0.0;
    int moving = 0;
    int trivial = 0;
};

double chordMm(const int64_t a[AXES], const int64_t b[AXES])
{
    double s = 0.0;
    for (int i = 0; i < AXES; ++i) {
        const double d = static_cast<double>(b[i] - a[i]) / static_cast<double>(STEPS_PER_MM);
        s += d * d;
    }
    return std::sqrt(s);
}

void setupModel(const ModelConfig& cfg, const std::vector<Move>& moves)
{
    MotionModel& m = sharedModel();
    m.init(cfg);
    for (const Move& mv : moves) {
        const float t[AXES] = {mv.x, mv.y, mv.z};
        const Status st = m.planner.addMove(t, mv.e, mv.feed);
        TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(st));
    }
    m.prime();
}

Stats runTrials(float pause_decel, const char* label, bool boundary = false, float max_block_mm = 0.0F)
{
    const std::vector<Move> moves = pathComposite(150.0F);
    ModelConfig cfg;
    cfg.mode = FillMode::Float;
    cfg.pause_decel = pause_decel;
    cfg.pause_at_boundary = boundary;
    cfg.planner.max_block_mm = max_block_mm;
    // Where a block ends, in steps (after splitting): a boundary pause must stop on one of these.
    std::vector<std::array<int64_t, AXES>> ends;
    {
        static Planner probe;
        probe.init(cfg.planner);
        for (const Move& mv : moves) {
            const float t[AXES] = {mv.x, mv.y, mv.z};
            TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok),
                              static_cast<int>(probe.addMove(t, mv.e, mv.feed)));
        }
        std::array<int64_t, AXES> e{};
        for (size_t i = 0; i < probe.size(); ++i) {
            for (int a = 0; a < AXES; ++a) {
                e[static_cast<size_t>(a)] += probe.at(i).steps[a];
            }
            ends.push_back(e);
        }
    }
    int off_boundary = 0;

    // The uninterrupted run is the reference for counts.
    const RunOut ref = runScenario(cfg, moves);
    TEST_ASSERT_TRUE(ref.finished);
    const Tick last_edge = ref.d.last_edge_any;
    MEASURE("B reference: %zu parts, last edge at tick %llu (%.3f s), counts %zu/%zu/%zu", ref.parts,
            static_cast<unsigned long long>(last_edge), ticksToUs(static_cast<double>(last_edge)) / 1e6,
            ref.d.edges[0].size(), ref.d.edges[1].size(), ref.d.edges[2].size());

    Rng rng(12345U);
    Stats st;
    int failures = 0;
    for (int trial = 0; trial < 100; ++trial) {
        const Tick p = rng.next() % last_edge;
        setupModel(cfg, moves);
        MotionModel& m = sharedModel();
        const uint64_t finished = p / BUF_BYTES;
        for (uint64_t i = 0; i < finished; ++i) {
            m.step();
        }
        const Tick request = p;
        const Tick hold = m.holdTick();
        StreamCounts at_p;
        StreamCounts at_h;
        const bool ok_p = m.sink.countsAt(request, at_p);
        const bool ok_h = m.sink.countsAt(hold, at_h);
        TEST_ASSERT_TRUE(ok_p && ok_h);

        PauseReport rep;
        TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.pause(&rep)));
        size_t guard = 0;
        while (!m.generator.stopped() && guard < 20000) {
            m.step();
            ++guard;
        }
        TEST_ASSERT_TRUE(m.generator.stopped());
        m.run(40);  // held at rest for a while: nothing may be emitted
        const Decoded stop = decodeStream(m.sink.record(), m.sink.recordedBytes());
        const Tick last_at_stop = stop.last_edge_any;

        TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(m.resume()));
        TEST_ASSERT_TRUE(m.runUntilIdle(100000));
        const Decoded full = decodeStream(m.sink.record(), m.sink.recordedBytes());

        bool ok = true;
        for (int a = 0; a < AXES; ++a) {
            ok = ok && full.edges[a].size() == ref.d.edges[a].size() && full.pos[a] == ref.d.pos[a];
        }
        ok = ok && !full.ends_high && full.bad_width == 0 && full.dir_setup_violations == 0 &&
             full.dir_hold_violations == 0 && m.generator.lateSteps() == 0 &&
             m.generator.spacingViolations() == 0 && m.generator.dirSetupViolations() == 0;
        if (!ok) {
            ++failures;
            MEASURE("B %s trial %d FAILED at tick %llu: edges %zu/%zu/%zu pos %lld/%lld/%lld late %u "
                    "spacing %u dir %u",
                    label, trial, static_cast<unsigned long long>(p), full.edges[0].size(),
                    full.edges[1].size(), full.edges[2].size(), static_cast<long long>(full.pos[0]),
                    static_cast<long long>(full.pos[1]), static_cast<long long>(full.pos[2]),
                    m.generator.lateSteps(), m.generator.spacingViolations(),
                    m.generator.dirSetupViolations());
        }

        // Time and distance from the request to the last step before the stop.
        if (rep.decel_parts == 0 && rep.held_blocks == 0) {
            ++st.trivial;
            continue;
        }
        const double f = static_cast<double>(TICK_HZ);
        const double total_t = last_at_stop > request ? static_cast<double>(last_at_stop - request) : 0.0;
        const double comm_t = static_cast<double>(hold - request);
        const double dec_t = last_at_stop > hold ? static_cast<double>(last_at_stop - hold) : 0.0;
        const double total_ms = total_t / f * 1000.0;
        const double comm_ms = comm_t / f * 1000.0;
        const double dec_ms = dec_t / f * 1000.0;
        const double total_mm = chordMm(at_p.pos, stop.pos);
        const double comm_mm = chordMm(at_p.pos, at_h.pos);
        const double dec_mm = chordMm(at_h.pos, stop.pos);
        ++st.moving;
        st.sum_total_ms += total_ms;
        st.max_total_ms = total_ms > st.max_total_ms ? total_ms : st.max_total_ms;
        st.max_committed_ms = comm_ms > st.max_committed_ms ? comm_ms : st.max_committed_ms;
        st.max_decel_ms = dec_ms > st.max_decel_ms ? dec_ms : st.max_decel_ms;
        st.max_total_mm = total_mm > st.max_total_mm ? total_mm : st.max_total_mm;
        st.max_committed_mm = comm_mm > st.max_committed_mm ? comm_mm : st.max_committed_mm;
        st.max_decel_mm = dec_mm > st.max_decel_mm ? dec_mm : st.max_decel_mm;
        const double v = static_cast<double>(rep.speed_at_hold);
        st.max_speed = v > st.max_speed ? v : st.max_speed;
        // The deceleration cannot take longer than speed / decel plus the quantisation of the
        // path onto steps (one step interval at the lowest speed that matters, 1 ms is generous).
        const double a_p = static_cast<double>(pause_decel > 0.0F ? pause_decel : cfg.planner.accel);
        if (boundary) {
            // Constant deceleration over decel_mm: it lasts 2 d / v. The stop is on a block end.
            bool on_end = false;
            for (const auto& e : ends) {
                bool same = true;
                for (int a = 0; a < AXES; ++a) {
                    same = same && e[static_cast<size_t>(a)] == stop.pos[a];
                }
                on_end = on_end || same;
            }
            off_boundary += on_end ? 0 : 1;
            const double bound = v > 0.0 ? 2.0 * static_cast<double>(rep.decel_mm) / v * 1000.0 : 0.0;
            TEST_ASSERT_TRUE_MESSAGE(dec_ms <= bound + 2.0, "boundary deceleration took too long");
            continue;
        }
        if (dec_ms > v / a_p * 1000.0 + 2.0) {
            MEASURE("B %s trial %d: request %llu hold %llu last_at_stop %llu dec %.2f ms, v %.1f, "
                    "bound %.2f ms, decel_mm %.2f parts %zu held %zu",
                    label, trial, static_cast<unsigned long long>(request),
                    static_cast<unsigned long long>(hold),
                    static_cast<unsigned long long>(last_at_stop), dec_ms, v, v / a_p * 1000.0,
                    static_cast<double>(rep.decel_mm), rep.decel_parts, rep.held_blocks);
        }
        TEST_ASSERT_TRUE_MESSAGE(dec_ms <= v / a_p * 1000.0 + 2.0, "deceleration took too long");
    }
    MEASURE("B %s: 100 pause points, %d moving, %d already ending; failures %d", label, st.moving,
            st.trivial, failures);
    MEASURE("B %s: request to last step: max %.2f ms (mean %.2f), %.2f mm; committed part max %.2f ms "
            "%.2f mm; deceleration max %.2f ms %.2f mm; highest speed at the hold tick %.1f mm/s",
            label, st.max_total_ms, st.moving ? st.sum_total_ms / st.moving : 0.0, st.max_total_mm,
            st.max_committed_ms, st.max_committed_mm, st.max_decel_ms, st.max_decel_mm, st.max_speed);
    if (boundary) {
        MEASURE("B %s: stops not on a block end: %d of %d", label, off_boundary, st.moving);
        TEST_ASSERT_EQUAL_INT(0, off_boundary);
    }
    TEST_ASSERT_EQUAL_INT(0, failures);
    return st;
}

}  // namespace

void testBPauseResume()
{
    (void)runTrials(0.0F, "decel=accel (5000 mm/s^2)");
    (void)runTrials(2500.0F, "decel=2500 mm/s^2");
    (void)runTrials(0.0F, "block boundary, decel at most 5000 mm/s^2", true);
    (void)runTrials(0.0F, "block boundary, blocks split at 10 mm", true, 10.0F);
    (void)runTrials(0.0F, "block boundary, blocks split at 2 mm", true, 2.0F);
}

}  // namespace vertex::spike
