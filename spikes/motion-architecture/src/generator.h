// Generator of the motion-architecture spike (#20): turns planned blocks into the byte stream,
// one buffer at a time, as a refill callback would. Throwaway.
//
// The seam with the planner is `Planner::pop`, which hands over a block with its entry and exit
// speeds fixed. The seam with the ring is `fill(buffer, size)`: the bytes it writes are
// committed. Step times come from `stepTick` (position as a function of time, inverted).
#pragma once

#include "part_timing.h"
#include "planner.h"
#include "types.h"

namespace vertex::spike
{

struct DirEvent
{
    Tick tick = 0;
    uint8_t level = 0;
};

/// A part loaded into the window with the per-axis cursor of the fill.
struct ActivePart
{
    PartTiming t{};
    PlannedBlock orig{};  // kept so a pause can give the part back
    int32_t k_next[AXES] = {};
    Tick next_tick[AXES] = {};
};

struct PauseReport
{
    Tick hold_tick = 0;         // first tick the pause can change (end of the committed ring)
    float speed_at_hold = 0.0F;  // mm/s
    float decel_mm = 0.0F;      // distance of the controlled deceleration after the hold tick
    size_t decel_parts = 0;
    size_t held_blocks = 0;
};

class Generator
{
public:
    static constexpr size_t WINDOW = WINDOW_PARTS;
    static constexpr size_t INJECT_CAP = 512;
    static constexpr size_t HELD_CAP = 320;
    static constexpr size_t DIR_QUEUE = 16;
    static constexpr uint32_t LEAD_TICKS = DIR_SETUP_TICKS + 4;

    using PartHook = void (*)(void* ctx, const PartTiming& part);

    void init(Planner* planner, FillMode mode);
    void setPartHook(PartHook hook, void* ctx)
    {
        hook_ = hook;
        hook_ctx_ = ctx;
    }
    void setPauseDecel(float mm_s2) { pause_decel_ = mm_s2; }
    /// Pause stops at a block boundary instead of mid-block (#20, decision 1 (c)).
    void setPauseAtBoundary(bool on) { pause_at_boundary_ = on; }

    /// The stream (re)starts at `tick`: DIR is re-asserted before the first step and the
    /// hardware level of DIR is taken as unknown.
    void restart(Tick tick);

    /// Loads and sets up (float) the parts that the next `size` bytes need: the work of a task.
    /// fill() calls it; calling it first leaves fill() with the stepping alone, to be timed.
    void prepare(size_t size);

    /// Writes the next `size` bytes (a buffer) of the stream.
    void fill(uint8_t* buf, size_t size);

    Tick nextFillTick() const { return next_fill_tick_; }

    /// Pause: replans from the first tick that can still be changed (`nextFillTick`): a
    /// controlled deceleration along the path, then the rest of the path is held.
    [[nodiscard]] Status pause(PauseReport* report);
    [[nodiscard]] Status resume();
    bool paused() const { return paused_; }
    /// Paused and the deceleration has been fully rendered.
    bool stopped() const
    {
        return paused_ && inject_count_ == 0 && window_count_ == 0 && cursor_tick_ <= next_fill_tick_;
    }
    /// Nothing in the window or the planner, no deceleration pending.
    bool idle() const
    {
        return inject_count_ == 0 && window_count_ == 0 && (paused_ || planner_->empty()) &&
               cursor_tick_ <= next_fill_tick_;
    }

    /// Drops everything (abort) and restarts the stream at `restart_tick`: the pulse spacing,
    /// the carry and the DIR levels of the dropped motion must not leak into what follows.
    void abortAll(Tick restart_tick);

    OpCounts& ops() { return ops_; }
    const uint64_t* placed() const { return placed_; }
    const int64_t* placedSigned() const { return placed_signed_; }
    uint32_t lateSteps() const { return late_; }
    uint32_t spacingViolations() const { return spacing_violations_; }
    uint32_t dirSetupViolations() const { return dir_violations_; }
    uint32_t windowOverflows() const { return window_overflows_; }
    /// Most parts held in the window right after the load step of a fill (#63).
    size_t windowMax() const { return window_max_; }
    /// Ticks the timeline was behind the buffer when the window ran empty with blocks waiting:
    /// the motion was delayed by that much (#63).
    uint64_t windowStallTicks() const { return window_stall_ticks_; }
    uint32_t dirOverflows() const { return dir_overflows_; }
    size_t heldCount() const { return held_count_; }
    FillMode mode() const { return mode_; }
    Tick cursorTick() const { return cursor_tick_; }

private:
    bool loadOne(Tick b0);
    void scheduleDir(ActivePart& ap);
    void pushDir(int axis, Tick tick, uint8_t level);

    Planner* planner_ = nullptr;
    FillMode mode_ = FillMode::Float;
    PartHook hook_ = nullptr;
    void* hook_ctx_ = nullptr;
    float pause_decel_ = 0.0F;
    bool pause_at_boundary_ = false;

    ActivePart window_[WINDOW];
    size_t window_head_ = 0;
    size_t window_count_ = 0;
    PlannedBlock inject_[INJECT_CAP];
    size_t inject_head_ = 0;
    size_t inject_count_ = 0;
    Block held_[HELD_CAP];
    size_t held_count_ = 0;
    bool paused_ = false;
    bool continuing_ = false;  // the next part continues the timeline (after a pause), no lead

    Tick next_fill_tick_ = 0;
    Tick cursor_tick_ = 0;
    int64_t cursor_frac_q_ = 0;

    // Direction: what the stream carries (fill) and what the last activated part needs (plan).
    uint8_t fill_dir_[AXES] = {};
    bool fill_valid_[AXES] = {};
    uint8_t plan_dir_[AXES] = {};
    bool plan_valid_[AXES] = {};
    DirEvent dir_q_[AXES][DIR_QUEUE];
    size_t dir_head_[AXES] = {};
    size_t dir_count_[AXES] = {};
    Tick axis_free_tick_[AXES] = {};  // earliest tick DIR may change (last step + pulse + hold)
    Tick restart_tick_ = 0;

    uint32_t carry_[AXES] = {};
    Tick last_start_[AXES] = {};
    bool have_last_[AXES] = {};
    uint64_t placed_[AXES] = {};
    int64_t placed_signed_[AXES] = {};
    uint32_t late_ = 0;
    uint32_t spacing_violations_ = 0;
    uint32_t dir_violations_ = 0;
    uint32_t window_overflows_ = 0;
    size_t window_max_ = 0;
    uint64_t window_stall_ticks_ = 0;
    uint32_t dir_overflows_ = 0;
    OpCounts ops_{};
};

}  // namespace vertex::spike
