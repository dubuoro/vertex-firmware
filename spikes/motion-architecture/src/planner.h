// Planner of the motion-architecture spike (#20): a fixed-capacity queue of linear moves,
// junction deviation, backward and forward passes. Throwaway.
//
// Cornering rule: junction deviation (the Grbl formulation). The speed at a corner comes from
// the angle between the two unit vectors, the acceleration and one length (the deviation, mm).
// It needs no per-axis jerk limit, gives a high speed on a polyline that approximates a curve
// (a small turning angle) and zero at a reversal, and its cost per block is one square root and
// one divide.
#pragma once

#include "types.h"

namespace vertex::spike
{

/// Trapezoid (or triangle) velocity profile of one block part. All floats; distances in mm,
/// times in seconds. d_acc + d_cru + d_dec is the part's length.
struct Profile
{
    float v_in = 0.0F;
    float v_pk = 0.0F;
    float v_out = 0.0F;
    float a = 0.0F;
    float d_acc = 0.0F;
    float d_cru = 0.0F;
    float d_dec = 0.0F;
    float t_acc = 0.0F;
    float t_cru = 0.0F;
    float t_dec = 0.0F;
};

Profile makeProfile(float length_mm, float v_in, float v_nominal, float v_out, float accel);

/// A linear move in step space. A part is a slice of it: steps k_first+1..k_last of each axis,
/// the geometry from fraction u_begin to u_end of the whole move. A whole block has
/// k_first = 0, k_last = |steps| and u 0..1.
struct Block
{
    int32_t steps[AXES] = {};
    int32_t e_steps = 0;
    int32_t k_first[AXES] = {};
    int32_t k_last[AXES] = {};
    float u_begin = 0.0F;
    float u_end = 1.0F;
    float length_mm = 0.0F;
    float unit[AXES] = {};
    float nominal_v = 0.0F;
    float accel = 0.0F;
    float max_entry_v2 = 0.0F;
    float entry_v2 = 0.0F;

    float partLength() const { return (u_end - u_begin) * length_mm; }
};

/// A block with its speeds fixed: what the generator takes.
struct PlannedBlock
{
    Block block;
    float v_in = 0.0F;
    float v_out = 0.0F;
};

struct PlannerOps
{
    uint64_t adds = 0;
    uint64_t pops = 0;
    uint64_t backward_visits = 0;
    uint64_t forward_visits = 0;
    uint64_t fmul = 0;
    uint64_t fdiv = 0;
    uint64_t fsqrt = 0;
    void clear() { *this = PlannerOps{}; }
};

struct PlannerConfig
{
    float accel = 5000.0F;           // mm/s^2
    float junction_dev = 0.05F;      // mm
    float max_axis_rate = 40000.0F;  // steps/s per axis (R)
    size_t depth = 256;              // queue depth in use, at most Planner::MAX_DEPTH
    float max_block_mm = 0.0F;       // 0: moves are not split
    float e_steps_per_mm = 400.0F;   // assumption, not measured
    bool incremental = false;        // stop the passes at blocks an add cannot change (#20)
    size_t recalc_every = 1;         // passes run on every Nth add; the entry speeds in between
                                     // stay valid but conservative (a new block enters at zero)
};

class Planner
{
public:
    static constexpr size_t CAPACITY = 256;
    // Pause holds the generator's window plus the queue and resume pushes it all back, so the
    // queue never takes more than what leaves room for the window (#48).
    static_assert(WINDOW_PARTS < CAPACITY, "the window must be smaller than the planner");
    static constexpr size_t MAX_DEPTH = CAPACITY - WINDOW_PARTS;

    void init(const PlannerConfig& config);
    void setPositionSteps(const int32_t steps[AXES]);

    /// Appends a move to absolute `target_mm` (XYZ) with absolute extruder position `e_mm`.
    [[nodiscard]] Status addMove(const float target_mm[AXES], float e_mm, float feed_mm_s);

    /// Hands the oldest block to the generator with its speeds fixed. The block after it keeps
    /// the entry speed this one was given.
    bool pop(PlannedBlock& out);

    /// Puts a block back at the front (resume after a pause). Entry speed is zero.
    [[nodiscard]] Status pushFront(const Block& block);

    void clear();
    /// Drops the queued blocks but keeps the junction memory, so blocks added later still
    /// corner against the last one added (pause moves the queue elsewhere).
    void discardQueue();
    /// Places a paused generator is holding for `resume`: addMove leaves them free.
    void setHeldReserve(size_t places) { held_reserve_ = places; }
    size_t size() const { return count_; }
    bool empty() const { return count_ == 0; }
    const Block& at(size_t i) const { return q_[(head_ + i) % CAPACITY]; }
    const PlannerOps& ops() const { return ops_; }
    PlannerOps& ops() { return ops_; }
    const PlannerConfig& config() const { return config_; }
    const int32_t* positionSteps() const { return pos_steps_; }

private:
    Block& slot(size_t i) { return q_[(head_ + i) % CAPACITY]; }
    [[nodiscard]] Status pushSteps(const int32_t delta[AXES], int32_t e_delta, float feed);
    void recalculate();
    void recalculateTail();

    PlannerConfig config_{};
    Block q_[CAPACITY];
    size_t head_ = 0;
    size_t count_ = 0;
    size_t held_reserve_ = 0;
    size_t adds_since_recalc_ = 0;
    size_t limit() const { return config_.depth < CAPACITY - held_reserve_ ? config_.depth : CAPACITY - held_reserve_; }
    int32_t pos_steps_[AXES] = {};
    int32_t pos_e_ = 0;
    float last_unit_[AXES] = {};
    float last_nominal_ = 0.0F;
    bool have_last_ = false;
    float front_lock_v2_ = 0.0F;  // entry speed squared of the front block, fixed
    PlannerOps ops_{};
};

}  // namespace vertex::spike
