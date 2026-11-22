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

/// Up to three impulses, the amplitudes summing to 1: p_s(t) = sum a[i] * p(t - t[i]).
struct ImpulseShaper
{
    size_t n = 0;
    float a[3] = {};
    uint32_t t[3] = {};  // ticks, t[0] = 0, increasing
};

/// ZV (2 impulses), MZV (3, 0.75 of the damped period) and EI (3, 5 % vibration tolerance) from
/// their usual definitions for a resonance of `f_hz` and damping ratio `zeta`. Not checked
/// against a vibrating system here: the number and spacing of the impulses are what the spike
/// uses (cost, lookahead).
ImpulseShaper makeShaperZv(float f_hz, float zeta);
ImpulseShaper makeShaperMzv(float f_hz, float zeta);
ImpulseShaper makeShaperEi(float f_hz, float zeta);

size_t shapedStepTicks(const PartTiming* parts, size_t n_parts, int axis, const ImpulseShaper& shaper,
                       Tick* out, size_t capacity, ShaperStats& stats);

/// Shaped step ticks of one axis over `parts`. Returns the number of steps written to `out`.
size_t shapedStepTicks(const PartTiming* parts, size_t n_parts, int axis,
                       const TwoImpulseShaper& shaper, Tick* out, size_t capacity,
                       ShaperStats& stats);

}  // namespace vertex::spike
