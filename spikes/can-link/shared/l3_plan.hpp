// L3a (issue #19, question 3, option A over CAN): what the main board needs to know about a
// table of segments. Throwaway. Header only, no target dependency, so a host test can include it.
#pragma once

#include <cstdint>

#include "l3_segment.hpp"

namespace l3 {

inline constexpr int64_t HALF_TICK = int64_t{1} << (PHASE_FRACTION_BITS - 1);

// Calls f(step, tick) for every step of a table, step counting from 1, tick in the table's ticks
// from time zero of the profile: the toolhead's arithmetic, so the main board's markers are
// where the toolhead's steps are planned.
template <typename F>
void forEachStep(const Seg* t, unsigned n, F f)
{
    int64_t phase = 0;
    uint32_t step = 0;
    for (unsigned i = 0; i < n; ++i) {
        const Seg& s = t[i];
        if (s.count == 0U) {
            phase = s.p;
            continue;
        }
        int64_t acc = static_cast<int64_t>(s.interval) << (PHASE_FRACTION_BITS - INTERVAL_FRACTION_BITS);
        for (unsigned j = 0; j < s.count; ++j) {
            phase += acc;
            acc += s.add;
            f(++step, (phase + HALF_TICK) >> PHASE_FRACTION_BITS);
        }
    }
}

// The tick of the first step each frame brings into play: that is when its data is needed, so a
// frame goes out a lead before it. An anchor takes the tick of the segment that follows it.
// Returns the number of frames written to `out` (n of them), or 0 if a table ends on an anchor.
inline unsigned frameNeededTicks(const Seg* t, unsigned n, int64_t* out)
{
    int64_t phase = 0;
    unsigned pending_anchors = 0;
    for (unsigned i = 0; i < n; ++i) {
        const Seg& s = t[i];
        if (s.count == 0U) {
            phase = s.p;
            ++pending_anchors;
            continue;
        }
        const int64_t first = (phase + static_cast<int64_t>(s.interval << (PHASE_FRACTION_BITS - INTERVAL_FRACTION_BITS)) + HALF_TICK) >>
                              PHASE_FRACTION_BITS;
        for (unsigned a = 0; a <= pending_anchors; ++a) {
            out[i - a] = first;
        }
        pending_anchors = 0;
        int64_t acc = static_cast<int64_t>(s.interval) << (PHASE_FRACTION_BITS - INTERVAL_FRACTION_BITS);
        for (unsigned j = 0; j < s.count; ++j) {
            phase += acc;
            acc += s.add;
        }
    }
    return pending_anchors == 0U ? n : 0U;
}

}  // namespace l3
