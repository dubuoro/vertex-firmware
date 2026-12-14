#pragma once

#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/motion/PartTiming.hpp"

namespace vertex::motion
{

// The queue of straight moves with junction deviation and an incremental backward pass (ADR 0007).
// The speeds of a block are fixed when it is popped. Owned by one context, the one that prepares
// the parts.
class Planner
{
  public:
    static constexpr uint32_t CAPACITY = 256;

    // Empties the queue and takes the position as zero.
    void init(const core::MachineConfig& config);

    // Appends a move to an absolute position. The position is kept in steps, so short moves do not
    // drift. Ok with nothing queued for a move under one step; Rejected, and nothing queued, when
    // the move, split in blocks, does not fit.
    [[nodiscard]] core::Status addMove(const float target_mm[core::AXIS_COUNT], float feed_mm_s);

    // The oldest block with its speeds fixed. The one after it keeps the entry speed it was given.
    bool pop(PlannedBlock& out);

    uint32_t size() const { return count_; }
    bool empty() const { return count_ == 0; }

  private:
    Block& slot(uint32_t i) { return queue_[(head_ + i) % CAPACITY]; }
    void push(const int32_t delta[core::AXIS_COUNT], float feed_mm_s);
    void recalculate(uint32_t added);

    Block queue_[CAPACITY];
    uint32_t head_ = 0;
    uint32_t count_ = 0;
    uint32_t pending_ = 0; // blocks added since the last pass
    int32_t position_[core::AXIS_COUNT] = {};
    float steps_per_mm_[core::AXIS_COUNT] = {};
    float max_speed_[core::AXIS_COUNT] = {}; // the lower of the axis limit and the step rate
    float max_accel_[core::AXIS_COUNT] = {};
    float last_unit_[core::AXIS_COUNT] = {};
    float last_nominal_ = 0.0F;
    bool have_last_ = false;
    float front_lock_v2_ = 0.0F; // the entry speed squared of the front block, fixed
};

} // namespace vertex::motion
