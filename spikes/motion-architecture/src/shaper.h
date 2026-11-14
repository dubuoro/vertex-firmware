// Stand-in two-impulse input shaper for the motion-architecture spike (#20, question 3).
// Throwaway; not a real shaper.
//
// The shaped position of an axis is the weighted sum of the unshaped position at two times:
//   p_s(t) = w1 * p(t) + (1 - w1) * p(t - delay)
// where p(t) is the position-as-function-of-time that the generator already evaluates (a part's
// profile, plus the steps of the parts before it). A step is emitted at the first tick where the
// shaped position crosses the next whole step. Nothing about the planner changes: the input is
// the same list of parts the unshaped generator takes.
//
// A step is an up or a down crossing of the signed position (#56), so a part that reverses is
// followed. The search is a bisection per step, which is the cost being measured, not a proposal.
// It assumes one crossing inside each bracket, which holds while a step takes longer than the
// first probe (64 ticks); a reversal inside one bracket would be skipped.
#pragma once

#include "part_timing.h"
#include "types.h"

namespace vertex::spike
{

struct TwoImpulseShaper
{
    float w1 = 0.5F;
    uint32_t delay_ticks = 16000;  // 8 ms
};

struct ShaperStats
{
    uint64_t steps = 0;
    uint64_t position_evals = 0;  // evaluations of p(t) (one profile evaluation each)
    uint64_t search_iterations = 0;
    bool truncated = false;  // `capacity` ran out while steps were still left
    int32_t end_pos = 0;     // signed position after the last step written, steps
};

/// Shaped step ticks of one axis over `parts`. Returns the number of steps written to `out`.
size_t shapedStepTicks(const PartTiming* parts, size_t n_parts, int axis,
                       const TwoImpulseShaper& shaper, Tick* out, size_t capacity,
                       ShaperStats& stats);

}  // namespace vertex::spike
