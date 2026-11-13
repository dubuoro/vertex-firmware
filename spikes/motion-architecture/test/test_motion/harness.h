// Shared helpers of the spike tests: stream decoding, the ideal reference and printing.
//
// The ideal reference below uses `double`. That is allowed here and only here: it is the
// yardstick the model is judged against, it is not part of the model.
#pragma once

#include <cstdio>
#include <vector>

#include "motion_model.h"
#include "unity.h"

namespace vertex::spike
{

/// One line of measurement output, also visible in a quiet test run.
#define MEASURE(...)                         \
    do {                                     \
        std::printf("MEASURE " __VA_ARGS__); \
        std::printf("\n");                   \
    } while (0)

struct Decoded
{
    std::vector<Tick> edges[AXES];  // tick of each rising STEP edge
    int64_t pos[AXES] = {};         // signed position, steps
    uint32_t bad_width = 0;         // pulses that are not exactly PULSE_TICKS long
    uint32_t dir_setup_violations = 0;
    uint32_t dir_hold_violations = 0;
    bool ends_high = false;
    uint32_t min_gap_ticks = 0xFFFFFFFFU;  // smallest distance between two edges of one axis
    Tick last_edge_any = 0;
};

Decoded decodeStream(const uint8_t* data, size_t n);

/// Ideal edge times in ticks (double), per axis, in stream order. `t` follows the exact
/// cumulative timeline of the parts; `loc` is relative to the start the model recorded for each
/// part, so it leaves out the drift of the timeline and keeps the error inside a part.
struct IdealEdges
{
    std::vector<double> t[AXES];
    std::vector<double> loc[AXES];
    double drift_end = 0.0;  // model start of the last part minus the ideal cumulative start
    double drift_max = 0.0;  // largest absolute such difference over all parts
};

/// Ideal time (double, ticks relative to the part start) of step k of an axis.
double idealStepRel(const PartTiming& p, int axis, int32_t k);

/// Exact duration of a part in ticks (double).
double idealDurationTicks(const PartTiming& p);

/// Builds the ideal edge list. A part whose recorded start is not the end of the part before
/// it (a stop, a restart) starts a new timeline at its recorded start.
IdealEdges buildIdeal(const PartTiming* parts, size_t n);

struct EdgeError
{
    double worst_abs = 0.0;    // ticks, against the ideal on the cumulative timeline
    double worst_local = 0.0;  // ticks, against the ideal relative to each part's recorded start
    double worst_round = 0.0;  // ticks, against the ideal rounded to the nearest tick
    uint64_t counted = 0;
    bool counts_equal = true;
};

EdgeError compareEdges(const Decoded& d, const IdealEdges& ideal);

inline double ticksToUs(double ticks)
{
    return ticks * 1.0e6 / static_cast<double>(TICK_HZ);
}

/// Collects the parts the generator activates.
struct PartLog
{
    static constexpr size_t CAP = 8192;
    PartTiming* parts = nullptr;
    size_t n = 0;
    static void hook(void* ctx, const PartTiming& p);
};

}  // namespace vertex::spike

namespace vertex::spike
{

struct Move
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float e = 0.0F;
    float feed = 100.0F;
};

struct RunOut
{
    Decoded d;
    EdgeError err;
    uint64_t expected_edges[AXES] = {};
    int64_t expected_pos[AXES] = {};
    size_t parts = 0;
    size_t buffers = 0;
    uint32_t late = 0;
    uint32_t spacing = 0;
    uint32_t dir_viol = 0;
    OpCounts ops;
    PlannerOps planner_ops;
    bool finished = false;
};

/// The shared model, part log and move lists of the tests (static storage, no heap).
MotionModel& sharedModel();
PartTiming* sharedParts();
PartLog& sharedLog();

/// Runs `moves` through a freshly initialised model: the queue is kept full, the ring primed,
/// the generator run until it is idle, then the stream decoded and compared with the ideal.
/// The model stays available through sharedModel() afterwards.
RunOut runScenario(const ModelConfig& cfg, const std::vector<Move>& moves);

/// Counts to expect: sum of |delta steps| per axis and the final signed position.
void expectedCounts(const std::vector<Move>& moves, uint64_t edges[AXES], int64_t pos[AXES]);

std::vector<Move> pathSquare(float side, float feed);
std::vector<Move> pathCircle(float radius, int segments, float feed);
std::vector<Move> pathCurve(int segments, float seg_mm, float amplitude, float feed);
std::vector<Move> pathLong(float length, float feed);
std::vector<Move> pathComposite(float feed);

/// Simple deterministic generator (xorshift32): the tests use fixed seeds.
struct Rng
{
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed) {}
    uint32_t next()
    {
        s ^= s << 13U;
        s ^= s >> 17U;
        s ^= s << 5U;
        return s;
    }
    uint32_t below(uint32_t n) { return next() % n; }
};

}  // namespace vertex::spike
