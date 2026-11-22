// Question E (#20 questions 3 to 5): room for input shaping and pressure advance.
#include <cmath>

#include "extrusion_sketch.h"
#include "harness.h"
#include "shaper.h"

namespace vertex::spike
{

namespace
{

void shaperCase(const char* name, const std::vector<Move>& moves, const TwoImpulseShaper& sh)
{
    ModelConfig cfg;
    cfg.mode = FillMode::Float;
    const RunOut r = runScenario(cfg, moves);
    TEST_ASSERT_TRUE(r.finished);
    const size_t n_parts = sharedLog().n;
    TEST_ASSERT_TRUE(n_parts < PartLog::CAP);
    const PartTiming* parts = sharedParts();

    for (int a = 0; a < 2; ++a) {
        std::vector<Tick> out(static_cast<size_t>(r.expected_edges[a]) + 16);
        ShaperStats stats;
        const size_t n = shapedStepTicks(parts, n_parts, a, sh, out.data(), out.size(), stats);
        const bool count_ok = n == r.expected_edges[a] && n == r.d.edges[a].size();
        bool mono = true;
        uint64_t min_gap = ~0ULL;
        for (size_t i = 1; i < n; ++i) {
            mono = mono && out[i] > out[i - 1];
            const uint64_t g = out[i] - out[i - 1];
            min_gap = g < min_gap ? g : min_gap;
        }
        double min_shift = 1e18;
        double max_shift = -1e18;
        for (size_t i = 0; i < n; ++i) {
            const double s = static_cast<double>(out[i]) - static_cast<double>(r.d.edges[a][i]);
            min_shift = s < min_shift ? s : min_shift;
            max_shift = s > max_shift ? s : max_shift;
        }
        const double tail = static_cast<double>(out[n - 1]) - static_cast<double>(r.d.edges[a][n - 1]);
        // How many parts must be kept for the delayed term: the most parts that start within one
        // delay of any part's start.
        size_t hist = 0;
        size_t j = 0;
        for (size_t i = 0; i < n_parts; ++i) {
            while (parts[i].start_tick > sh.delay_ticks + parts[j].end_tick && j < i) {
                ++j;
            }
            hist = (i - j + 1) > hist ? (i - j + 1) : hist;
        }
        MEASURE("E shaper %s axis %c: w1 %.2f delay %u ticks (%.1f ms = %.1f buffers): steps %zu "
                "(expected %llu) count_ok %d, monotone %d, min gap %llu ticks, shift of each edge "
                "%.0f..%.0f ticks, last edge %.1f ticks after the unshaped one (delay %u), "
                "position evaluations %.1f per step, search iterations %.1f per step, parts to keep "
                "%zu",
                name, "XY"[a], static_cast<double>(sh.w1), sh.delay_ticks,
                static_cast<double>(sh.delay_ticks) * 1000.0 / TICK_HZ,
                static_cast<double>(sh.delay_ticks) / BUF_BYTES, n,
                static_cast<unsigned long long>(r.expected_edges[a]), count_ok ? 1 : 0, mono ? 1 : 0,
                static_cast<unsigned long long>(min_gap), min_shift, max_shift, tail, sh.delay_ticks,
                static_cast<double>(stats.position_evals) / static_cast<double>(stats.steps),
                static_cast<double>(stats.search_iterations) / static_cast<double>(stats.steps), hist);
        TEST_ASSERT_TRUE(count_ok);
        TEST_ASSERT_FALSE(stats.truncated);
        TEST_ASSERT_EQUAL_INT64(r.d.pos[a], stats.end_pos);
        TEST_ASSERT_TRUE(mono);
        TEST_ASSERT_TRUE(min_gap > PULSE_TICKS);
        // The last step is placed by a position search. Near the end of a deceleration the speed is
        // close to zero and a float position cannot resolve the time (see the findings): the last
        // edge can come early by tens of ticks. The count and the order stay exact.
        TEST_ASSERT_TRUE(std::fabs(tail - static_cast<double>(sh.delay_ticks)) <= 100.0);
    }
}

}  // namespace

void testEShaper()
{
    TwoImpulseShaper sh;
    sh.w1 = 0.5F;
    sh.delay_ticks = 16000;
    std::vector<Move> stair;
    stair.push_back(Move{30.0F, 0.0F, 0.0F, 0.0F, 100.0F});
    stair.push_back(Move{30.0F, 20.0F, 0.0F, 0.0F, 100.0F});
    stair.push_back(Move{60.0F, 20.0F, 0.0F, 0.0F, 100.0F});
    stair.push_back(Move{60.0F, 40.0F, 0.0F, 0.0F, 100.0F});
    shaperCase("stair, 4 blocks", stair, sh);

    // 0.1 mm segments at 400 mm/s: many short parts inside the delay.
    std::vector<Move> fine;
    for (int i = 1; i <= 300; ++i) {
        const float p = 0.0707F * static_cast<float>(i);
        fine.push_back(Move{p, p, 0.0F, 0.0F, 400.0F});
    }
    shaperCase("0.1 mm segments", fine, sh);
}

// ZV, MZV and EI (2, 3 and 3 impulses) for an assumed resonance of 50 Hz and damping 0.1 (the
// machine's are not measured): cost per step and the lookahead each one adds, on the same two
// paths as above, with the exactness checks of the stand-in.
void testEShaperTypes()
{
    struct Named
    {
        const char* name;
        ImpulseShaper s;
    };
    const Named shapers[3] = {{"ZV", makeShaperZv(50.0F, 0.1F)},
                              {"MZV", makeShaperMzv(50.0F, 0.1F)},
                              {"EI", makeShaperEi(50.0F, 0.1F)}};
    std::vector<Move> stair;
    stair.push_back(Move{30.0F, 0.0F, 0.0F, 0.0F, 100.0F});
    stair.push_back(Move{30.0F, 20.0F, 0.0F, 0.0F, 100.0F});
    stair.push_back(Move{60.0F, 20.0F, 0.0F, 0.0F, 100.0F});
    stair.push_back(Move{60.0F, 40.0F, 0.0F, 0.0F, 100.0F});
    std::vector<Move> fine;
    for (int i = 1; i <= 300; ++i) {
        const float p = 0.0707F * static_cast<float>(i);
        fine.push_back(Move{p, p, 0.0F, 0.0F, 400.0F});
    }
    const std::vector<Move>* paths[2] = {&stair, &fine};
    const char* path_name[2] = {"stair", "0.1 mm segments"};
    for (const Named& nm : shapers) {
        for (int pi = 0; pi < 2; ++pi) {
            ModelConfig cfg;
            cfg.mode = FillMode::Float;
            const RunOut r = runScenario(cfg, *paths[pi]);
            TEST_ASSERT_TRUE(r.finished);
            const size_t n_parts = sharedLog().n;
            const PartTiming* parts = sharedParts();
            std::vector<Tick> out(static_cast<size_t>(r.expected_edges[0]) + 16);
            ShaperStats stats;
            const size_t n = shapedStepTicks(parts, n_parts, 0, nm.s, out.data(), out.size(), stats);
            bool mono = true;
            uint64_t min_gap = ~0ULL;
            for (size_t i = 1; i < n; ++i) {
                mono = mono && out[i] > out[i - 1];
                const uint64_t g = out[i] - out[i - 1];
                min_gap = g < min_gap ? g : min_gap;
            }
            const double tail = static_cast<double>(out[n - 1]) - static_cast<double>(r.d.edges[0][n - 1]);
            const uint32_t span = nm.s.t[nm.s.n - 1];
            MEASURE("E shaper %s (%zu impulses, span %u ticks = %.1f ms = %.1f buffers) on %s, axis "
                    "X: steps %zu of %llu, monotone %d, min gap %llu ticks, last edge %.0f ticks after "
                    "the unshaped one, position evaluations %.1f per step",
                    nm.name, nm.s.n, span, static_cast<double>(span) * 1000.0 / TICK_HZ,
                    static_cast<double>(span) / BUF_BYTES, path_name[pi], n,
                    static_cast<unsigned long long>(r.expected_edges[0]), mono ? 1 : 0,
                    static_cast<unsigned long long>(min_gap), tail,
                    static_cast<double>(stats.position_evals) / static_cast<double>(stats.steps));
            TEST_ASSERT_EQUAL_UINT64(r.expected_edges[0], n);
            TEST_ASSERT_FALSE(stats.truncated);
            TEST_ASSERT_EQUAL_INT64(r.d.pos[0], stats.end_pos);
            TEST_ASSERT_TRUE(mono);
            TEST_ASSERT_TRUE(min_gap > PULSE_TICKS);
            TEST_ASSERT_TRUE(std::fabs(tail - static_cast<double>(span)) <= 100.0);
        }
    }
}

// #56: a path that reverses on X, and an output buffer that is too small.
void testEShaperReversal()
{
    TwoImpulseShaper sh;
    ModelConfig cfg;
    cfg.mode = FillMode::Float;
    std::vector<Move> there_and_back;
    there_and_back.push_back(Move{30.0F, 0.0F, 0.0F, 0.0F, 100.0F});
    there_and_back.push_back(Move{0.0F, 0.0F, 0.0F, 0.0F, 100.0F});
    const RunOut r = runScenario(cfg, there_and_back);
    TEST_ASSERT_TRUE(r.finished);
    const size_t n_parts = sharedLog().n;
    const PartTiming* parts = sharedParts();
    std::vector<Tick> out(static_cast<size_t>(r.expected_edges[0]) + 16);
    ShaperStats stats;
    const size_t n = shapedStepTicks(parts, n_parts, 0, sh, out.data(), out.size(), stats);
    MEASURE("E shaper reversal: %zu steps of %llu unshaped, end position %d", n,
            static_cast<unsigned long long>(r.expected_edges[0]), stats.end_pos);
    // It ends where the path ends, not at the sum of the absolute steps.
    TEST_ASSERT_EQUAL_INT32(0, stats.end_pos);
    TEST_ASSERT_FALSE(stats.truncated);
    // The turn rounds off: the shaped path may skip the step pair at the very top, no more.
    TEST_ASSERT_TRUE(n <= r.expected_edges[0] && n + 8 >= r.expected_edges[0]);
    for (size_t i = 1; i < n; ++i) {
        TEST_ASSERT_TRUE(out[i] > out[i - 1]);
    }
    // A buffer that is too small is reported.
    ShaperStats cut;
    const size_t m = shapedStepTicks(parts, n_parts, 0, sh, out.data(), n / 2, cut);
    TEST_ASSERT_EQUAL_UINT32(n / 2, m);
    TEST_ASSERT_TRUE(cut.truncated);
}

void testEPressureAdvance()
{
    static Planner pl;
    PlannerConfig pc;
    pl.init(pc);
    const std::vector<Move> moves = pathComposite(150.0F);
    for (const Move& m : moves) {
        const float t[AXES] = {m.x, m.y, m.z};
        TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(pl.addMove(t, m.e, m.feed)));
    }
    const double k_pa = 0.04;  // seconds, a typical order of magnitude (an assumption)
    double max_pos_diff = 0.0;     // E steps, linear interpolation against the profile
    double max_pa_term = 0.0;      // E steps in flight at the highest speed
    double max_pa_err = 0.0;       // E steps of error in the PA term if only E steps are known
    double max_jump = 0.0;         // step in the PA term at a block boundary from E rounding
    double prev_end_ve = 0.0;
    int64_t e_total = 0;
    PlannedBlock pb;
    size_t blocks = 0;
    double last_ve_end = 0.0;
    while (pl.pop(pb)) {
        const Block& b = pb.block;
        const Profile pr = makeProfile(b.partLength(), pb.v_in, b.nominal_v, pb.v_out, b.accel);
        const double total_t = static_cast<double>(pr.t_acc + pr.t_cru + pr.t_dec);
        const double len = static_cast<double>(b.partLength());
        const double e = static_cast<double>(b.e_steps);
        e_total += b.e_steps;
        const double ve_lin = e / total_t;
        for (int j = 0; j <= 200; ++j) {
            const float tau = static_cast<float>(total_t * j / 200.0);
            const ProfileState st = profileAt(pr, tau);
            const double e_true = e * static_cast<double>(st.s) / len;
            const double e_lin = e * (total_t * j / 200.0) / total_t;
            const double diff = std::fabs(e_true - e_lin);
            max_pos_diff = diff > max_pos_diff ? diff : max_pos_diff;
            const double ve_true = e / len * static_cast<double>(st.v);
            max_pa_term = k_pa * ve_true > max_pa_term ? k_pa * ve_true : max_pa_term;
            const double err = k_pa * std::fabs(ve_true - ve_lin);
            max_pa_err = err > max_pa_err ? err : max_pa_err;
        }
        const double ve_start = e / len * static_cast<double>(pr.v_in);
        if (blocks > 0) {
            const double jump = k_pa * std::fabs(ve_start - prev_end_ve);
            max_jump = jump > max_jump ? jump : max_jump;
        }
        prev_end_ve = e / len * static_cast<double>(pr.v_out);
        last_ve_end = prev_end_ve;
        ++blocks;
    }
    MEASURE("E pressure advance (K = %.2f s, assumed): %zu blocks, E steps %lld; with the profile: PA term "
            "up to %.1f E steps in flight, ends at %.3f (stopped, so the total stays exact); from E "
            "steps alone (linear): up to %.1f E steps of position error and %.1f steps of error in "
            "the PA term; step in the PA term at a junction from E-step rounding up to %.2f",
            k_pa, blocks, static_cast<long long>(e_total), max_pa_term, k_pa * last_ve_end,
            max_pos_diff, max_pa_err, max_jump);
    TEST_ASSERT_TRUE(std::fabs(last_ve_end) < 1e-3);
    TEST_ASSERT_TRUE(max_pa_err > 1.0);

    // Link cost of the sketches.
    const double blocks_s[3] = {5000.0, 500.0, 200.0};
    const char* shapes[3] = {"0.1 mm at 500 mm/s", "1 mm at 500 mm/s", "2.5 mm at 500 mm/s"};
    for (int i = 0; i < 3; ++i) {
        MEASURE("E link %-20s %6.0f blocks/s: A %zu B = %7.0f B/s, B %zu B = %7.0f B/s, C %zu B x %u/s "
                "= %5.0f B/s",
                shapes[i], blocks_s[i], sizeof(ExtrusionSegmentA),
                blocks_s[i] * static_cast<double>(sizeof(ExtrusionSegmentA)), sizeof(ExtrusionSegmentB),
                blocks_s[i] * static_cast<double>(sizeof(ExtrusionSegmentB)), sizeof(ExtrusionSampleC),
                1000000U / SAMPLE_C_INTERVAL_US,
                static_cast<double>(sizeof(ExtrusionSampleC)) * 1.0e6 / SAMPLE_C_INTERVAL_US);
    }
}

}  // namespace vertex::spike
