// L3 (issue #19, question 3), option A: one segment of timestamped extruder steps, as the host
// model (sim/l3_sim.cpp) encodes it and the toolhead plays it. Throwaway.
//
// The struct is the toolhead's table entry, not the wire format: on the wire a segment is one
// 8-byte frame (interval 28 bits, add 16, count 12, flags 8) and an anchor another; here the
// anchor's 64-bit phase takes a field of its own so that the bench can play the host's tables as
// they are.
#pragma once

#include <cstdint>

namespace l3 {

inline constexpr int PHASE_FRACTION_BITS = 16;     // phase and add, in ticks
inline constexpr int INTERVAL_FRACTION_BITS = 12;  // interval field, in ticks

struct Seg {
    int64_t p;          // anchor (count 0): phase of the virtual previous step, 2^-16 tick
    uint32_t interval;  // segment: 16.12 fixed point ticks
    int16_t add;        // segment: change of the interval per step, 2^-16 tick
    uint16_t count;     // segment: steps; 0 marks an anchor
};
static_assert(sizeof(Seg) == 16, "a table entry is 16 bytes");

}  // namespace l3
