// Question D (#33): float accuracy over a long move and over ten hours, and the tick width.
#include <cmath>

#include "harness.h"

namespace vertex::spike
{

namespace
{

/// Ideal step times (ticks, double) of a single trapezoid move on one axis, from rest to rest,
/// computed from the inputs alone and not from anything the planner produced.
std::vector<double> independentIdeal(int32_t n_steps, double v, double a)
{
    std::vector<double> t;
    const double f = static_cast<double>(TICK_HZ);
    const double len = static_cast<double>(n_steps) / static_cast<double>(STEPS_PER_MM);
    const double d_a = v * v / (2.0 * a);
    const double t_a = v / a;
    const double t_c = (len - 2.0 * d_a) / v;
    const double total = 2.0 * t_a + t_c;
    for (int32_t k = 1; k <= n_steps; ++k) {
        const double s = static_cast<double>(k) / static_cast<double>(STEPS_PER_MM);
        double tt;
        if (s <= d_a) {
            tt = std::sqrt(2.0 * s / a);
        } else if (s <= len - d_a) {
            tt = t_a + (s - d_a) / v;
        } else {
            tt = total - std::sqrt(2.0 * (len - s) / a);
        }
        t.push_back(tt * f);
    }
    return t;
}

struct LongCase
{
    float length;
    float feed;
    const char* name;
};

void runLong(const LongCase& c, FillMode mode, float max_block_mm)
{
    ModelConfig cfg;
    cfg.mode = mode;
    cfg.planner.max_block_mm = max_block_mm;
    const std::vector<Move> mv = pathLong(c.length, c.feed);
    const RunOut r = runScenario(cfg, mv);
    TEST_ASSERT_TRUE(r.finished);
    TEST_ASSERT_FALSE(r.d.ends_high);
    const int32_t n = static_cast<int32_t>(std::lround(c.length * STEPS_PER_MM));
    const float v_f = c.feed < 500.0F ? c.feed : 500.0F;
    const std::vector<double> ideal = independentIdeal(n, static_cast<double>(v_f), 5000.0);
    const PartTiming& p0 = sharedParts()[0];
    const double start = static_cast<double>(p0.start_tick) +
                         static_cast<double>(p0.frac_q) / 4294967296.0;
    const bool counts_ok = r.d.edges[0].size() == static_cast<size_t>(n) && r.d.pos[0] == n;
    double worst = 0.0;
    double worst_early = 0.0;  // first second
    double worst_late = 0.0;   // last second
    const double total = ideal.empty() ? 0.0 : ideal.back();
    for (size_t i = 0; i < r.d.edges[0].size() && i < ideal.size(); ++i) {
        const double e = std::fabs(static_cast<double>(r.d.edges[0][i]) - (start + ideal[i]));
        worst = e > worst ? e : worst;
        if (ideal[i] < static_cast<double>(TICK_HZ)) {
            worst_early = e > worst_early ? e : worst_early;
        }
        if (ideal[i] > total - static_cast<double>(TICK_HZ)) {
            worst_late = e > worst_late ? e : worst_late;
        }
    }
    MEASURE("D long %-18s %s block cap %4.0f mm: parts %3zu, %.2f s, counts_ok %d, worst edge error "
            "%.2f ticks (%.2f us; 1-tick criterion %s), first second %.2f, last second %.2f",
            c.name, mode == FillMode::Float ? "float  " : "integer", static_cast<double>(max_block_mm),
            r.parts, total / static_cast<double>(TICK_HZ), counts_ok ? 1 : 0, worst,
            ticksToUs(worst), worst <= 1.0 ? "met" : "NOT met", worst_early, worst_late);
    TEST_ASSERT_TRUE(counts_ok);
    // A float step time that jitters must not push a step into the pulse spacing of the one
    // before it (#55): the generator would count a violation and delay it.
    MEASURE("D long %-18s %s block cap %4.0f mm: min gap %u ticks, late %u, spacing violations %u",
            c.name, mode == FillMode::Float ? "float  " : "integer", static_cast<double>(max_block_mm),
            r.d.min_gap_ticks, r.late, r.spacing);
    TEST_ASSERT_EQUAL_UINT32(0, r.late);
    TEST_ASSERT_EQUAL_UINT32(0, r.spacing);
    TEST_ASSERT_EQUAL_UINT32(0, r.d.bad_width);
    // What the error should be: half a tick of rounding plus two float roundings (2^-24 each,
    // relative) on a quantity that grows with the move's duration. The 1-tick criterion of #20 is
    // reported in the line above, not asserted: it does not hold for a 15 s move in float.
    const double bound = 0.5 + total * 2.0 * 5.96e-8;
    TEST_ASSERT_TRUE_MESSAGE(worst <= bound, "error is larger than rounding plus float epsilon");
}

}  // namespace

void testDLongMoves()
{
    const LongCase cases[] = {
        {300.0F, 20.0F, "300 mm at 20"},
        {300.0F, 500.0F, "300 mm at 500"},
        {299.9375F, 19.37F, "299.9375 at 19.37"},
        {299.9375F, 487.3F, "299.9375 at 487.3"},
        {100.0F, 5.0F, "100 mm at 5 (20 s)"},
    };
    for (const LongCase& c : cases) {
        runLong(c, FillMode::Float, 0.0F);
        runLong(c, FillMode::Integer, 0.0F);
        runLong(c, FillMode::Float, 5.0F);
        runLong(c, FillMode::Integer, 5.0F);
    }
}

namespace
{

struct TenHour
{
    uint64_t blocks = 0;
    uint64_t steps = 0;
    Tick end_tick = 0;
    double worst_local = 0.0;
    double worst_abs = 0.0;
    double drift_end = 0.0;
    double drift_max = 0.0;
    double float_abs_err[6] = {};  // worst error of a float absolute tick, per hour bucket (0..5)
};

TenHour runTenHours(FillMode mode, double hours, float split_mm)
{
    static Planner pl;
    static PartTiming part;
    PlannerConfig pc;
    pc.max_block_mm = split_mm;
    pl.init(pc);
    OpCounts ops;
    TenHour out;
    Tick cursor = 0;
    int64_t frac_q = 0;
    double cum = 0.0;  // ideal cumulative start, double
    const double target = hours * 3600.0 * static_cast<double>(TICK_HZ);

    // A repeating pattern of 3.7 to 5.3 mm moves at 10 mm/s: the same float rounding every
    // cycle, which is the worst case for a bias that accumulates.
    const Move cycle[8] = {{3.7F, 0.0F, 0.0F, 0.0F, 10.0F},  {3.7F, 5.3F, 0.0F, 0.0F, 10.0F},
                           {0.0F, 5.3F, 0.0F, 0.0F, 10.0F},  {0.0F, 0.0F, 0.0F, 0.0F, 10.0F},
                           {2.1F, 3.3F, 0.9F, 0.0F, 10.0F},  {2.1F, 0.0F, 0.9F, 0.0F, 10.0F},
                           {0.0F, 3.3F, 0.0F, 0.0F, 10.0F},  {0.0F, 0.0F, 0.0F, 0.0F, 10.0F}};
    size_t ci = 0;
    bool first = true;
    while (static_cast<double>(cursor) < target) {
        while (pl.size() < 12) {
            const Move& m = cycle[ci % 8];
            ++ci;
            const float t[AXES] = {m.x, m.y, m.z};
            if (pl.addMove(t, 0.0F, m.feed) == Status::QueueFull) {
                break;
            }
        }
        PlannedBlock pb;
        if (!pl.pop(pb)) {
            break;
        }
        setupPart(part, pb, cursor, frac_q, ops);
        const double model_start =
            static_cast<double>(cursor) + static_cast<double>(frac_q) / 4294967296.0;
        if (first) {
            cum = model_start;
            first = false;
        }
        const double drift = model_start - cum;
        out.drift_end = drift;
        out.drift_max = std::fabs(drift) > out.drift_max ? std::fabs(drift) : out.drift_max;
        for (int a = 0; a < AXES; ++a) {
            for (int32_t k = part.k_first[a] + 1; k <= part.k_last[a]; ++k) {
                const Tick tick = stepTick(part, a, k, mode, ops);
                const double rel = idealStepRel(part, a, k);
                const double el = std::fabs(static_cast<double>(tick) - (model_start + rel));
                const double ea = std::fabs(static_cast<double>(tick) - (cum + rel));
                out.worst_local = el > out.worst_local ? el : out.worst_local;
                out.worst_abs = ea > out.worst_abs ? ea : out.worst_abs;
                ++out.steps;
                const double hour = static_cast<double>(tick) / (3600.0 * static_cast<double>(TICK_HZ));
                const size_t bucket = hour < 1.0 ? 0 : (hour < 2.0 ? 1 : (hour < 5.0 ? 2 : (hour < 8.0 ? 3 : (hour < 10.0 ? 4 : 5))));
                const double fe = std::fabs(static_cast<double>(static_cast<float>(tick)) -
                                            static_cast<double>(tick));
                out.float_abs_err[bucket] = fe > out.float_abs_err[bucket] ? fe : out.float_abs_err[bucket];
            }
        }
        cum += idealDurationTicks(part);
        advanceCursor(cursor, frac_q, part.total_q);
        ++out.blocks;
    }
    out.end_tick = cursor;
    return out;
}

}  // namespace

void testDTenHours()
{
    const FillMode modes[2] = {FillMode::Float, FillMode::Integer};
    for (FillMode mode : modes) {
        for (float split : {0.0F}) {
            const TenHour r = runTenHours(mode, 10.0, split);
            const double ppm = r.drift_end / static_cast<double>(r.end_tick) * 1.0e6;
            MEASURE("D ten hours %s block cap %.0f mm: %llu blocks, %llu steps, end tick %llu "
                    "(%.1f x 2^32), worst edge error inside a block %.3f ticks, worst against the "
                    "cumulative ideal %.1f ticks, timeline drift at the end %.1f ticks (%.4f ppm), "
                    "largest drift %.1f",
                    mode == FillMode::Float ? "float  " : "integer", static_cast<double>(split),
                    static_cast<unsigned long long>(r.blocks), static_cast<unsigned long long>(r.steps),
                    static_cast<unsigned long long>(r.end_tick),
                    static_cast<double>(r.end_tick) / 4294967296.0, r.worst_local, r.worst_abs,
                    r.drift_end, ppm, r.drift_max);
            MEASURE("D ten hours %s block cap %.0f mm: a float absolute tick would err by up to "
                    "[<1 h, 1-2 h, 2-5 h, 5-8 h, 8-10 h] = %.0f / %.0f / %.0f / %.0f / %.0f ticks",
                    mode == FillMode::Float ? "float  " : "integer", static_cast<double>(split),
                    r.float_abs_err[0], r.float_abs_err[1], r.float_abs_err[2], r.float_abs_err[3],
                    r.float_abs_err[4]);
            TEST_ASSERT_TRUE(static_cast<double>(r.end_tick) >= 36000.0 * static_cast<double>(TICK_HZ));
            TEST_ASSERT_TRUE_MESSAGE(r.worst_local <= 1.0, "an edge inside a block is further than 1 tick");
        }
    }
    const double wrap_s = 4294967296.0 / static_cast<double>(TICK_HZ);
    MEASURE("D a 32-bit tick counter at %u Hz wraps after %.1f s (%.2f min); a 64-bit one after "
            "%.0f years",
            TICK_HZ, wrap_s, wrap_s / 60.0,
            18446744073709551616.0 / static_cast<double>(TICK_HZ) / 31557600.0);
}

}  // namespace vertex::spike
