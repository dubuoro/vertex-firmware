// Question F: cost, as operation counts that transfer to the target (host timings are not used).
#include <cmath>

#include "harness.h"

namespace vertex::spike
{

namespace
{

struct PerStep
{
    OpCounts c;
    uint64_t n = 0;
};

void printPerStep(const char* mode, const char* phase, const PerStep& p)
{
    const double n = static_cast<double>(p.n);
    MEASURE("F per step %s %-6s (%7llu steps): float mul/add %.1f, div %.1f, sqrt %.1f | int64 mul "
            "%.1f, other %.1f, isqrt %.1f",
            mode, phase, static_cast<unsigned long long>(p.n), static_cast<double>(p.c.fmul) / n,
            static_cast<double>(p.c.fdiv) / n, static_cast<double>(p.c.fsqrt) / n,
            static_cast<double>(p.c.i64mul) / n, static_cast<double>(p.c.i64other) / n,
            static_cast<double>(p.c.isqrt) / n);
}

}  // namespace

void testFCost()
{
    // A 200 mm move at 400 mm/s from rest to rest: all three phases.
    static Planner pl;
    PlannerConfig pc;
    pl.init(pc);
    const float t[AXES] = {200.0F, 0.0F, 0.0F};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(pl.addMove(t, 0.0F, 400.0F)));
    PlannedBlock pb;
    TEST_ASSERT_TRUE(pl.pop(pb));
    static PartTiming part;
    for (FillMode mode : {FillMode::Float, FillMode::Integer}) {
        OpCounts setup;
        setupPart(part, pb, 1000, 0, setup);
        PerStep ph[3];
        for (int32_t k = part.k_first[0] + 1; k <= part.k_last[0]; ++k) {
            const int which = k <= part.ka_last[0] ? 0 : (k <= part.kc_last[0] ? 1 : 2);
            (void)stepTick(part, 0, k, mode, ph[which].c);
            ++ph[which].n;
        }
        const char* mn = mode == FillMode::Float ? "float  " : "integer";
        printPerStep(mn, "accel", ph[0]);
        printPerStep(mn, "cruise", ph[1]);
        printPerStep(mn, "decel", ph[2]);
        MEASURE("F per part (setup, runs in a task, float in both variants): float mul/add %llu, div "
                "%llu, sqrt %llu (counted for a cruise part; a triangle adds a square root), "
                "3 axes active would add 2 x (33 mul/add + 3 div)",
                static_cast<unsigned long long>(setup.fmul), static_cast<unsigned long long>(setup.fdiv),
                static_cast<unsigned long long>(setup.fsqrt));
        TEST_ASSERT_TRUE(ph[1].n > 0);
    }

    // Per buffer, on workloads that load the fill: R on three axes, and 0.1 mm segments.
    std::vector<Move> three;
    three.push_back(Move{300.0F, 300.0F, 300.0F, 0.0F, 1000.0F});
    std::vector<Move> fine;
    for (int i = 1; i <= 600; ++i) {
        const float p = 0.0707F * static_cast<float>(i);
        fine.push_back(Move{p, p, 0.0F, 0.0F, 400.0F});
    }
    struct W
    {
        const char* name;
        const std::vector<Move>* moves;
    };
    const W works[2] = {{"3 axes at R (300 mm on X, Y and Z, 40,000 steps/s each)", &three},
                        {"0.1 mm segments at 400 mm/s on X and Y", &fine}};
    for (const W& w : works) {
        for (FillMode mode : {FillMode::Float, FillMode::Integer}) {
            ModelConfig cfg;
            cfg.mode = mode;
            const RunOut r = runScenario(cfg, *w.moves);
            TEST_ASSERT_TRUE(r.finished);
            // Only buffers that carried steps count: the idle ones at the ends are cheap.
            uint64_t active_buffers = 0;
            {
                std::vector<uint8_t> seen;
                const uint8_t* rec = sharedModel().sink.record();
                const size_t nb = sharedModel().sink.recordedBytes() / BUF_BYTES;
                for (size_t b = 0; b < nb; ++b) {
                    bool any = false;
                    for (size_t i = 0; i < BUF_BYTES && !any; ++i) {
                        any = (rec[b * BUF_BYTES + i] & 0x07U) != 0;
                    }
                    active_buffers += any ? 1 : 0;
                }
            }
            const double nb = static_cast<double>(active_buffers);
            const OpCounts& o = r.ops;
            MEASURE("F per buffer, %s, %s: %llu buffers with steps; per buffer: steps %.1f, parts %.2f, "
                    "float mul/add %.0f, div %.1f, sqrt %.1f | int64 mul %.0f, other %.0f, isqrt %.1f | "
                    "bytes written 1024 clear + %.0f pulse",
                    w.name, mode == FillMode::Float ? "float fill  " : "integer fill",
                    static_cast<unsigned long long>(active_buffers),
                    static_cast<double>(o.steps) / nb, static_cast<double>(o.parts) / nb,
                    static_cast<double>(o.fmul) / nb, static_cast<double>(o.fdiv) / nb,
                    static_cast<double>(o.fsqrt) / nb, static_cast<double>(o.i64mul) / nb,
                    static_cast<double>(o.i64other) / nb, static_cast<double>(o.isqrt) / nb,
                    static_cast<double>(o.steps) * PULSE_TICKS / nb);
        }
    }
}

void testFPlannerCost()
{
    const size_t depths[6] = {8, 16, 32, 64, 128, Planner::MAX_DEPTH};
    constexpr double SEG = 0.1;
    constexpr double A = 5000.0;
    for (size_t depth : depths) {
        static Planner pl;
        PlannerConfig pc;
        pc.depth = depth;
        pl.init(pc);
        float x = 0.0F;
        auto add = [&]() {
            x += 0.1F;
            const float t[AXES] = {x, 0.0F, 0.0F};
            return pl.addMove(t, 0.0F, 500.0F);
        };
        while (pl.size() < depth) {
            TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(add()));
        }
        // Steady state: the generator takes one block, the host adds one.
        PlannedBlock pb;
        double plateau = 0.0;
        PlannerOps before;
        uint64_t n_add = 0;
        for (int i = 0; i < 1500; ++i) {
            TEST_ASSERT_TRUE(pl.pop(pb));
            plateau = static_cast<double>(pb.v_in);
            if (i == 500) {
                before = pl.ops();
            }
            if (i >= 500) {
                ++n_add;
            }
            TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(add()));
        }
        const PlannerOps& o = pl.ops();
        const double adds = static_cast<double>(n_add);
        const double visits = static_cast<double>(o.backward_visits + o.forward_visits -
                                                  before.backward_visits - before.forward_visits) / adds;
        const double ceiling = std::sqrt(2.0 * A * SEG * static_cast<double>(depth));
        MEASURE("F planner depth %3zu, 0.1 mm collinear blocks, feed 500: speed reached %.1f mm/s "
                "(ceiling sqrt(2 a depth L) = %.1f), per added block: %.1f block visits, float "
                "mul/add %.1f, div %.1f, sqrt %.1f",
                depth, plateau, ceiling, visits,
                static_cast<double>(o.fmul - before.fmul) / adds,
                static_cast<double>(o.fdiv - before.fdiv) / adds,
                static_cast<double>(o.fsqrt - before.fsqrt) / adds);
        // Cycles per visit are NOT measured here. The table says what load follows if a visit costs
        // c cycles at 240 MHz and 5,000 blocks arrive per second.
        MEASURE("F planner depth %3zu: share of one 240 MHz core at 5,000 blocks/s if a visit costs "
                "20 / 40 / 80 cycles (assumed, not measured): %.1f%% / %.1f%% / %.1f%%",
                depth, visits * 5000.0 * 20.0 / 240.0e6 * 100.0, visits * 5000.0 * 40.0 / 240.0e6 * 100.0,
                visits * 5000.0 * 80.0 / 240.0e6 * 100.0);
        if (depth == Planner::MAX_DEPTH) {
            TEST_ASSERT_TRUE(plateau >= 0.98 * ceiling);
        }
        if (depth == 8) {
            TEST_ASSERT_TRUE(plateau <= ceiling + 1.0);
        }
    }
}

// Passes on every Kth add only (#20): the speed the planner reaches and the visits per add on the
// worst shape (0.1 mm collinear blocks at feed 500, one popped per added), full and incremental
// passes with the same K, whose entry speeds must stay equal.
void testFPlannerBatched()
{
    for (size_t depth : {size_t{64}, Planner::MAX_DEPTH}) {
        for (size_t k : {size_t{1}, size_t{2}, size_t{4}, size_t{8}, size_t{16}, size_t{32}}) {
            static Planner pl[2];
            PlannerConfig pc;
            pc.depth = depth;
            pc.recalc_every = k;
            float x = 0.0F;
            double plateau = 0.0;
            double visits[2] = {};
            for (int mode = 0; mode < 2; ++mode) {
                pc.incremental = mode == 1;
                pl[mode].init(pc);
            }
            PlannedBlock pb[2];
            PlannerOps before[2];
            for (int i = 0; i < 1500 + static_cast<int>(depth); ++i) {
                x += 0.1F;
                const float t[AXES] = {x, 0.0F, 0.0F};
                const bool popping = pl[0].size() >= depth;
                for (int mode = 0; mode < 2; ++mode) {
                    if (popping) {
                        TEST_ASSERT_TRUE(pl[mode].pop(pb[mode]));
                    }
                    TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok),
                                      static_cast<int>(pl[mode].addMove(t, 0.0F, 500.0F)));
                }
                if (popping) {
                    TEST_ASSERT_EQUAL_FLOAT(pb[0].v_in, pb[1].v_in);
                    plateau = static_cast<double>(pb[0].v_in);
                }
                if (i == static_cast<int>(depth) + 500) {
                    before[0] = pl[0].ops();
                    before[1] = pl[1].ops();
                }
                for (size_t q = 0; q < pl[0].size(); ++q) {
                    TEST_ASSERT_EQUAL_FLOAT(pl[0].at(q).entry_v2, pl[1].at(q).entry_v2);
                }
            }
            for (int mode = 0; mode < 2; ++mode) {
                const PlannerOps& o = pl[mode].ops();
                visits[mode] = static_cast<double>(o.backward_visits + o.forward_visits -
                                                   before[mode].backward_visits -
                                                   before[mode].forward_visits) / 1000.0;
            }
            MEASURE("F planner depth %3zu, passes every %2zu adds: speed reached %.1f mm/s, visits "
                    "per added block full %.1f, incremental %.1f",
                    depth, k, plateau, visits[0], visits[1]);
        }
    }
}

// The incremental planner against the full recalculation: same random moves and pops, every
// entry speed compared bit for bit after each operation, then the visits per add on the shape of
// testFPlannerCost (0.1 mm collinear blocks at feed 500) and on random moves.
void testFPlannerIncremental()
{
    uint32_t seed = 12345U;
    auto rnd = [&seed]() {
        seed = seed * 1664525U + 1013904223U;
        return static_cast<float>(seed >> 8) / 16777216.0F;
    };
    const size_t depths[3] = {8, 64, Planner::MAX_DEPTH};
    for (size_t depth : depths) {
        static Planner full;
        static Planner inc;
        PlannerConfig pc;
        pc.depth = depth;
        full.init(pc);
        pc.incremental = true;
        inc.init(pc);
        float p[AXES] = {};
        uint64_t compared = 0;
        for (int i = 0; i < 20000; ++i) {
            if (rnd() < 0.45F && !full.empty()) {
                PlannedBlock a;
                PlannedBlock b;
                TEST_ASSERT_TRUE(full.pop(a));
                TEST_ASSERT_TRUE(inc.pop(b));
                TEST_ASSERT_EQUAL_FLOAT(a.v_in, b.v_in);
                TEST_ASSERT_EQUAL_FLOAT(a.v_out, b.v_out);
                continue;
            }
            // Mostly short collinear-ish steps, sometimes a turn or a reversal.
            const float r = rnd();
            const float len = r < 0.7F ? 0.1F : 0.1F + rnd() * 30.0F;
            const float turn = rnd();
            float dir[AXES] = {1.0F, 0.0F, 0.0F};
            if (turn < 0.05F) {
                dir[0] = -1.0F;
            } else if (turn < 0.15F) {
                dir[1] = rnd() - 0.5F;
            }
            for (int a = 0; a < AXES; ++a) {
                p[a] += dir[a] * len;
                if (p[a] > 200.0F || p[a] < -200.0F) {
                    p[a] = 0.0F;
                }
            }
            const float feed = rnd() < 0.2F ? 20.0F + rnd() * 300.0F : 500.0F;
            const Status s1 = full.addMove(p, 0.0F, feed);
            const Status s2 = inc.addMove(p, 0.0F, feed);
            TEST_ASSERT_EQUAL(static_cast<int>(s1), static_cast<int>(s2));
            TEST_ASSERT_EQUAL(full.size(), inc.size());
            for (size_t k = 0; k < full.size(); ++k) {
                TEST_ASSERT_EQUAL_FLOAT(full.at(k).entry_v2, inc.at(k).entry_v2);
                ++compared;
            }
        }
        MEASURE("F incremental planner, depth %3zu: %llu entry speeds compared with the full "
                "recalculation, all equal",
                depth, static_cast<unsigned long long>(compared));
        const double n_adds = static_cast<double>(full.ops().adds);
        MEASURE("F incremental planner, depth %3zu, random moves (70%% of 0.1 mm, 5%% reversals, "
                "10%% turns): visits per added block full %.1f, incremental %.1f",
                depth,
                static_cast<double>(full.ops().backward_visits + full.ops().forward_visits) / n_adds,
                static_cast<double>(inc.ops().backward_visits + inc.ops().forward_visits) / n_adds);
    }

    for (size_t depth : {size_t{8}, size_t{16}, size_t{32}, size_t{64}, size_t{128}, Planner::MAX_DEPTH}) {
        double visits[2] = {};
        for (int mode = 0; mode < 2; ++mode) {
            static Planner pl;
            PlannerConfig pc;
            pc.depth = depth;
            pc.incremental = mode == 1;
            pl.init(pc);
            float x = 0.0F;
            auto add = [&]() {
                x += 0.1F;
                const float t[AXES] = {x, 0.0F, 0.0F};
                return pl.addMove(t, 0.0F, 500.0F);
            };
            while (pl.size() < depth) {
                TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(add()));
            }
            PlannedBlock pb;
            PlannerOps before;
            for (int i = 0; i < 1500; ++i) {
                TEST_ASSERT_TRUE(pl.pop(pb));
                if (i == 500) {
                    before = pl.ops();
                }
                TEST_ASSERT_EQUAL(static_cast<int>(Status::Ok), static_cast<int>(add()));
            }
            const PlannerOps& o = pl.ops();
            visits[mode] = static_cast<double>(o.backward_visits + o.forward_visits -
                                               before.backward_visits - before.forward_visits) / 1000.0;
        }
        MEASURE("F incremental planner depth %3zu, 0.1 mm collinear blocks, feed 500: visits per "
                "added block full %.1f, incremental %.1f",
                depth, visits[0], visits[1]);
    }
}

}  // namespace vertex::spike
