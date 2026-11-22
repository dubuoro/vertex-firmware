// Step times of one block part: position as a function of time, inverted per axis. Throwaway.
//
// A part is a trapezoid in distance. The k-th step of an axis happens when the axis has covered
// k steps, that is at fraction (k - kb) / m of the part, where kb is the (possibly fractional)
// step coordinate the part starts at and m the span in steps. The time at that distance is a
// closed form in each phase:
//   accel   t = (sqrt(lam^2 + c x) - lam) * G              x = k - kb
//   cruise  t = Ta + (x - xa) * P
//   decel   t = T - (sqrt(lam^2 + c x_e) - lam) * G        x_e = ke - k
// with lam = 2 v0 / (v0 + v1), c = 4 (1 - lam) / (steps in the phase) and G = (v0 + v1) / (2 a)
// in ticks. Nothing here is a division in the step loop and no term is large, so a float is
// enough for a part of a few hundred thousand ticks; the integer variant does the same in
// fixed point (Q32 ticks, 64-bit square root) so that it can run where the FPU cannot.
#pragma once

#include "planner.h"
#include "types.h"

namespace vertex::spike
{

enum class FillMode : uint8_t
{
    Float,
    Integer,
};

struct PartTiming
{
    // Timeline: the part starts at start_tick + frac_q / 2^32 ticks, frac_q in [-0.5, 0.5).
    Tick start_tick = 0;
    int64_t frac_q = 0;
    uint64_t total_q = 0;  // duration, Q32 ticks
    Tick end_tick = 0;     // start of whatever follows (the cursor after this part)

    // Geometry.
    int32_t n[AXES] = {};
    int32_t k_first[AXES] = {};
    int32_t k_last[AXES] = {};
    int8_t dir[AXES] = {};
    float kb[AXES] = {};
    float ke[AXES] = {};
    float m[AXES] = {};
    int32_t ka_last[AXES] = {};
    int32_t kc_last[AXES] = {};
    Profile prof{};

    // Float constants.
    float ta = 0.0F;
    float tc = 0.0F;
    float td = 0.0F;
    float frac_half = 0.5F;
    float lam_a = 0.0F;
    float lam_d = 0.0F;
    float lam_a2 = 0.0F;
    float lam_d2 = 0.0F;
    float ga = 0.0F;
    float gd = 0.0F;
    float ca[AXES] = {};
    float cd[AXES] = {};
    float pc[AXES] = {};
    float xa[AXES] = {};

    // Integer constants.
    uint64_t ta_q = 0;
    uint64_t a_a[AXES] = {};
    uint64_t b_a[AXES] = {};
    uint64_t a_d[AXES] = {};
    uint64_t b_d[AXES] = {};
    int32_t kca[AXES] = {};
    int32_t kef[AXES] = {};
    uint64_t pc_q[AXES] = {};
    uint64_t cru_q[AXES] = {};
    uint64_t lam_a_i = 0;
    uint64_t lam_d_i = 0;
    uint64_t g_a_i = 0;
    uint64_t g_d_i = 0;
    uint8_t sh_a = 0;
    uint8_t sh_d = 0;
};

/// Float setup of a part (runs in a task: it uses the FPU, a division and square roots).
void setupPart(PartTiming& p, const PlannedBlock& pb, Tick start, int64_t frac_q, OpCounts& ops);

/// Absolute tick of step k (1-based, absolute index on the whole block) of one axis.
Tick stepTick(const PartTiming& p, int axis, int32_t k, FillMode mode, OpCounts& ops);

/// Moves a timeline cursor (integer tick plus Q32 fraction) forward by `total_q`.
void advanceCursor(Tick& tick, int64_t& frac_q, uint64_t total_q);

struct ProfileState
{
    float s = 0.0F;  // distance from the part's start, mm
    float v = 0.0F;  // speed, mm/s
};

/// Position as a function of time within a part, `tau` in seconds.
ProfileState profileAt(const Profile& p, float tau);

}  // namespace vertex::spike
