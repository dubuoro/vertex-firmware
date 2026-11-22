// Candidate shapes of an extrusion sink for the motion-architecture spike (#20 questions 4 and 5).
// Sketches only: they exist to have their size checked and counted, not to be chosen. The link
// spike (#19) decides what the link can carry.
#pragma once

#include "types.h"

namespace vertex::spike
{

/// Sketch A: E steps per block and nothing else. The toolhead can only interpolate linearly, so
/// it cannot apply pressure advance (which needs the velocity profile of the block).
struct ExtrusionSegmentA
{
    uint32_t start_tick;     // when the block starts, on the shared time base
    int32_t e_steps;         // signed
    uint32_t duration_ticks;
};
static_assert(sizeof(ExtrusionSegmentA) == 12, "sketch A is 12 bytes");

/// Sketch B: the block's profile as well, so the toolhead integrates and applies pressure
/// advance itself. Phase durations in ticks, speeds in E steps per second (the XY profile scaled
/// by the block's E per mm).
struct ExtrusionSegmentB
{
    uint32_t start_tick;
    int32_t e_steps;
    uint32_t t_acc_ticks;
    uint32_t t_cru_ticks;
    uint32_t t_dec_ticks;
    float v_in_e;   // E steps/s
    float v_pk_e;
    float v_out_e;
};
static_assert(sizeof(ExtrusionSegmentB) == 32, "sketch B is 32 bytes");

/// Sketch C: the main board applies pressure advance and sends the result: the corrected E
/// steps per fixed interval. The toolhead only spreads them over the interval.
struct ExtrusionSampleC
{
    int8_t e_steps;  // in one interval; the interval is fixed by the link (here 1 ms)
};
static_assert(sizeof(ExtrusionSampleC) == 1, "sketch C is 1 byte per interval");

constexpr uint32_t SAMPLE_C_INTERVAL_US = 1000;

}  // namespace vertex::spike
