// Question A (#20 criterion 1): exactness of the stream against the closed-form ideal.
#include "harness.h"

namespace vertex::spike
{

namespace
{

struct Case
{
    const char* name;
    std::vector<Move> moves;
};

void checkCase(const Case& c, FillMode mode, double limit_ticks)
{
    ModelConfig cfg;
    cfg.mode = mode;
    const RunOut r = runScenario(cfg, c.moves);
    const char* mn = mode == FillMode::Float ? "float  " : "integer";
    bool counts_ok = r.finished && r.err.counts_equal;
    for (int a = 0; a < AXES; ++a) {
        counts_ok = counts_ok && r.d.edges[a].size() == r.expected_edges[a] &&
                    r.d.pos[a] == r.expected_pos[a];
    }
    MEASURE("A %-9s %s parts %5zu edges %7zu/%7zu/%7zu (expected %7llu/%7llu/%7llu) pos_ok %d "
            "worst: abs %.3f t (%.3f us), local %.3f, vs rounded ideal %.0f; late %u spacing %u "
            "dir %u width %u min_gap %u",
            c.name, mn, r.parts, r.d.edges[0].size(), r.d.edges[1].size(), r.d.edges[2].size(),
            static_cast<unsigned long long>(r.expected_edges[0]),
            static_cast<unsigned long long>(r.expected_edges[1]),
            static_cast<unsigned long long>(r.expected_edges[2]), counts_ok ? 1 : 0,
            r.err.worst_abs, ticksToUs(r.err.worst_abs), r.err.worst_local, r.err.worst_round,
            r.late, r.spacing, r.dir_viol, r.d.bad_width, r.d.min_gap_ticks);
    TEST_ASSERT_TRUE(r.finished);
    TEST_ASSERT_TRUE_MESSAGE(counts_ok, "step count or final position differs from the command");
    TEST_ASSERT_FALSE(r.d.ends_high);
    TEST_ASSERT_EQUAL_UINT32(0, r.d.bad_width);
    TEST_ASSERT_EQUAL_UINT32(0, r.late);
    TEST_ASSERT_EQUAL_UINT32(0, r.spacing);
    TEST_ASSERT_EQUAL_UINT32(0, r.d.dir_setup_violations);
    TEST_ASSERT_EQUAL_UINT32(0, r.d.dir_hold_violations);
    TEST_ASSERT_TRUE_MESSAGE(r.err.worst_abs <= limit_ticks, "an edge is further than 1 tick");
}

}  // namespace

void testAExactness()
{
    std::vector<Case> cases;
    cases.push_back(Case{"square", pathSquare(50.0F, 200.0F)});
    cases.push_back(Case{"circle", pathCircle(20.0F, 120, 150.0F)});
    cases.push_back(Case{"curve", pathCurve(600, 0.1F, 5.0F, 200.0F)});
    cases.push_back(Case{"long", pathLong(300.0F, 100.0F)});
    cases.push_back(Case{"composite", pathComposite(150.0F)});
    for (const Case& c : cases) {
        checkCase(c, FillMode::Float, 1.0);
        checkCase(c, FillMode::Integer, 1.0);
    }
}

}  // namespace vertex::spike
