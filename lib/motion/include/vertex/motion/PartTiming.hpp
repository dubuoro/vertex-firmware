#pragma once

#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/RamCode.hpp"
#include "vertex/motion/StepLanes.hpp"

namespace vertex::motion
{

// The lanes of a move: the axes, then the extruder. E is timed like an axis and is not part of the
// geometry (ADR 0026).
constexpr uint8_t E_LANE = core::AXIS_COUNT;
constexpr uint8_t LANES = core::AXIS_COUNT + 1;

// A linear move in step space, or a part of it: steps k_first+1..k_last of each lane, the geometry
// from fraction u_begin to u_end of the whole move.
struct Block
{
    int32_t steps[LANES] = {};
    int32_t k_first[LANES] = {};
    int32_t k_last[LANES] = {};
    float u_begin = 0.0F;
    float u_end = 1.0F;
    float length_mm = 0.0F; // of the whole move
    float unit[core::AXIS_COUNT] = {};
    float nominal_v = 0.0F;
    float accel = 0.0F;
    float max_entry_v2 = 0.0F;
    float entry_v2 = 0.0F;
    float advance_s = 0.0F; // the pressure advance of its E
    bool smooth = false;    // the job has an advance: E goes through the window
    uint8_t fan = 0;        // the duty of the part cooler while it plays

    float partLength() const { return (u_end - u_begin) * length_mm; }
};

// A block with its speeds fixed: what the generator takes.
struct PlannedBlock
{
    Block block;
    float v_in = 0.0F;
    float v_out = 0.0F;
};

// The step times of one part, as the integer constants of a closed form per phase of its trapezoid
// (ADR 0007): in Q32 ticks, so that the step interrupt, which cannot use the FPU, reads them alone.
struct PartTiming
{
    uint64_t start_tick = 0; // the part starts at start_tick + frac_q / 2^32
    int64_t frac_q = 0;
    uint64_t total_q = 0;  // the duration
    uint64_t end_tick = 0; // set by the caller from advanceCursor
    bool ends_moving = false;

    int32_t k_first[LANES] = {};
    int32_t k_last[LANES] = {};
    int8_t dir[LANES] = {};
    int32_t ka_last[LANES] = {}; // the last step of the acceleration
    int32_t kc_last[LANES] = {}; // the last step of the cruise
    int32_t kca[LANES] = {};
    int32_t kef[LANES] = {};
    uint64_t a_a[LANES] = {};
    uint64_t b_a[LANES] = {};
    uint64_t a_d[LANES] = {};
    uint64_t b_d[LANES] = {};
    uint64_t pc_q[LANES] = {};
    uint64_t cru_q[LANES] = {};
    uint64_t lam_a = 0;
    uint64_t lam_d = 0;
    uint64_t g_a = 0;
    uint64_t g_d = 0;
    uint8_t sh_a = 0;
    uint8_t sh_d = 0;
};

// The acceleration, the cruise and the deceleration of a part: how long, and from which distance
// along it, mm, at which speed and acceleration.
constexpr uint8_t PHASES = 3;
struct Phase
{
    float seconds;
    float s_mm;
    float v;
    float a;
};
void partPhases(const PlannedBlock& planned, Phase (&out)[PHASES]);

// Float setup of a part: it runs in a task, never in the step interrupt (ADR 0002).
void setupPart(PartTiming& part, const PlannedBlock& planned, uint64_t start_tick, int64_t frac_q);

// The tick of step k of one axis, 1-based and counted on the whole block.
// ISR-SAFE
VERTEX_RAM_CODE uint64_t stepTick(const PartTiming& part, uint8_t axis, int32_t k);

// The floor of the square root, the cost of a ramp step.
// ISR-SAFE
VERTEX_RAM_CODE uint32_t isqrt64(uint64_t x);

// Where a part is at a tick, for a pause that cuts it there.
struct CutPoint
{
    int32_t k[LANES]; // the last step of each lane whose tick is before the cut
    float u;          // the fraction of the block reached
    float v;          // the speed there, mm/s
};
// Task context. `planned` is what `part` was set up from.
CutPoint cutPart(const PartTiming& part, const PlannedBlock& planned, uint64_t cut_tick);

// Moves a timeline cursor (a tick and a Q32 fraction) forward by `total_q`.
void advanceCursor(uint64_t& tick, int64_t& frac_q, uint64_t total_q);

} // namespace vertex::motion
