#pragma once

#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/motion/BedMesh.hpp"
#include "vertex/motion/PartTiming.hpp"

namespace vertex::motion
{

// The queue of straight moves with junction deviation and an incremental backward pass (ADR 0007).
// The speeds of a block are fixed when it is popped, and it stays in the queue until released, so
// that a pause can go back to it. Owned by one context, the one that prepares the parts.
class Planner
{
  public:
    static constexpr uint32_t CAPACITY = 256;
    // A line is cut into blocks of at most this length, which restores the exactness of a float
    // setup (ADR 0007).
    static constexpr float MAX_BLOCK_MM = 5.0F;
    // The longest line addMove can take, even into an empty queue. One block less than the
    // capacity, so that the rounding of the length cannot tip a line at the limit over it.
    static constexpr float MAX_LINE_MM = static_cast<float>(CAPACITY - 1U) * MAX_BLOCK_MM;
    // A block does not last less than this at its nominal speed. A block is a part of the stream,
    // the interrupt holds 56 of them, and the motion task may be 2 ms late (the longest gap seen on
    // the bench): 4 ms over 56 parts is 71 us (ADR 0018).
    // A job acceleration below this is raised to it: near zero, a block would last past any use.
    static constexpr float MIN_JOB_ACCEL_MM_S2 = 50.0F;
    static constexpr float MIN_BLOCK_S = 71.0e-6F;

    // The queue is the caller's: large, and only this context touches it.
    explicit Planner(Block (&queue)[CAPACITY]) : queue_(queue) {}
    // Empties the queue and takes the position as zero.
    void init(const core::MachineConfig& config);

    // An axis given as NaN is held where the planner has it. Appends a move to an absolute
    // position, feeding `e_delta_mm` of filament. The position is kept in steps, so short moves do
    // not drift; E has no position here, and the fraction of a step is carried to the next move. Ok
    // with nothing queued for a move under one step; Rejected, and nothing queued, when the move,
    // split in blocks, does not fit. A move of E alone has the length of its filament, and starts
    // and ends at rest. The limits of the job for the moves added after; zero leaves one as it is.
    // They only lower what the configuration allows (configuration §4).
    void setLimits(float velocity_mm_s, float accel_mm_s2);
    // The pressure advance, s, of the moves added after. It goes to those with XY motion and a
    // positive E.
    void setPressureAdvance(float seconds) { advance_s_ = seconds; }
    // The duty of the part cooler for the moves added after.
    void setFan(uint8_t duty) { fan_ = duty; }
    uint8_t fan() const { return fan_; }
    // The mesh that corrects the Z of the moves added after, or none. It is read at every move, so
    // it stays as it is while it is set. Setting it moves nothing: the next move that names an axis
    // takes Z to where the mesh says.
    void setMesh(const BedMesh* mesh) { mesh_ = mesh; }
    // How far the motor of Z stands from the Z asked for, at every height, from the moves added
    // after on: spread along the first of them.
    void setZOffset(float mm) { z_offset_ = mm; }
    // Z is the one asked for; the steps carry the correction of the mesh, at the ends of the
    // blocks, and the offset. A `raw` move, or one that names no axis, is not corrected, and a held
    // Z is then that of the motor.
    [[nodiscard]] core::Status addMove(const float target_mm[core::AXIS_COUNT], float e_delta_mm,
                                       float feed_mm_s, bool raw = false);

    // The next block with its speeds fixed. The one after it keeps the entry speed it was given.
    // While braking, the next piece of the brake, or false once it has stopped.
    bool pop(PlannedBlock& out);
    // Takes the axes of `mask` as being at these positions, mm. With no block held only.
    // Z is that of the motor when `raw`, as at a switch, or else the one asked for.
    void setPosition(const float mm[core::AXIS_COUNT], uint8_t mask, bool raw = false);
    // Drops every block held, popped or not. The position stays at the end of the last move added.
    void discard();
    // With a brake stopped and all of it put out: drops what was not, and the position is where
    // the axes stopped.
    void drop();
    // Z as it was asked for, without the correction.
    float positionMm(uint8_t axis) const { return axis == Z ? z_mm_ : motorMm(axis); }
    // Frees the n oldest popped blocks.
    void release(uint32_t n);
    uint32_t poppedCount() const { return popped_; }
    // Popped block i, 0 the oldest.
    const Block& popped(uint32_t i) const { return queue_[(head_ + i) % CAPACITY]; }

    // The queue goes back to popped block `from` (poppedCount() for the next one to pop). With `u`
    // above its u_begin, that block starts there and at the step counts `k`. pop() then brakes from
    // `v`, each block at its own acceleration, splitting the block where the speed reaches zero.
    void brake(uint32_t from, float u, const int32_t k[LANES], float v);
    bool stopped() const { return braking_ && brake_v_ == 0.0F; }
    // Leaves the brake and plans what is queued again from rest.
    void resume();

    uint32_t size() const { return count_; }
    bool empty() const { return count_ == 0; }

  private:
    static constexpr uint8_t Z = 2;

    // The steps of Z for a Z asked for over a place in steps of X and Y.
    int32_t motorZ(int32_t x, int32_t y, float z_mm, float offset_mm) const;
    void settleZ(float z_mm, bool named, bool raw, bool z_named);
    float motorMm(uint8_t axis) const
    {
        return static_cast<float>(position_[axis]) / steps_per_mm_[axis];
    }
    // Block i of those not popped.
    Block& slot(uint32_t i) { return queue_[(head_ + popped_ + i) % CAPACITY]; }
    bool popBrake(PlannedBlock& out);
    void consume();
    // `e_ratio` is the filament of each mm of path, 0 for a move of E alone.
    void push(const int32_t delta[LANES], float feed_mm_s, float e_ratio, bool follows);
    void recalculate(uint32_t added);

    Block (&queue_)[CAPACITY];
    uint32_t head_ = 0;   // the oldest block held, popped or not
    uint32_t popped_ = 0; // popped and not released
    uint32_t count_ = 0;  // not popped
    bool braking_ = false;
    float brake_v_ = 0.0F;
    uint32_t pending_ = 0;                    // blocks added since the last pass
    int32_t position_[core::AXIS_COUNT] = {}; // of the motors
    float z_mm_ = 0.0F;                       // the Z asked for
    const BedMesh* mesh_ = nullptr;
    bool corrected_ = false;   // the steps of Z carry the mesh and the offset
    float z_offset_ = 0.0F;    // for the next move
    float z_offset_at_ = 0.0F; // in `position_`
    float z_max_mm_ = 0.0F;
    float steps_per_mm_[core::AXIS_COUNT] = {};
    float max_speed_[core::AXIS_COUNT] = {}; // the lower of the axis limit and the step rate
    float max_accel_[core::AXIS_COUNT] = {};
    float job_velocity_ = 0.0F; // none until a line sets one
    float job_accel_ = 0.0F;
    float advance_s_ = 0.0F;
    uint8_t fan_ = 0;
    float last_unit_[core::AXIS_COUNT] = {};
    float last_nominal_ = 0.0F;
    float last_ratio_ = 0.0F;
    float e_steps_per_mm_ = 0.0F;
    float e_max_speed_ = 0.0F;
    float e_max_accel_ = 0.0F;
    float e_max_jump_ = 0.0F;
    float e_rem_ = 0.0F; // steps of E asked for and not yet in a block, at most half of one
    bool have_last_ = false;
    float front_lock_v2_ = 0.0F; // the entry speed squared of the front block, fixed
};

} // namespace vertex::motion
