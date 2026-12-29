#include "vertex/motion/Planner.hpp"

#include <cmath>

#include "vertex/motion/StepLanes.hpp"

namespace vertex::motion
{

namespace
{

// The deviation of the model (ADR 0007): the speed at a corner is that of an arc this far from it.
constexpr float JUNCTION_DEVIATION_MM = 0.05F;
constexpr uint32_t PASS_EVERY = 16; // adds between two passes of a long queue
constexpr uint32_t PASS_ALWAYS_BELOW = 32;
// 1 mm/min. A part of more than 2^31 ticks (18 min) overflows the fixed-point times; at this speed
// a block of MAX_BLOCK_MM takes 300 s.
constexpr float MIN_SPEED_MM_S = 1.0F / 60.0F;
// A brake that ends this close to the end of the path ends there: the planned stop, seen through
// float, would otherwise leave a few steps held.
constexpr float STOP_SLACK_MM = 0.05F;

float magnitude(float x)
{
    return x < 0.0F ? -x : x;
}

} // namespace

void Planner::init(const core::MachineConfig& config)
{
    head_ = 0;
    popped_ = 0;
    count_ = 0;
    braking_ = false;
    brake_v_ = 0.0F;
    pending_ = 0;
    have_last_ = false;
    front_lock_v2_ = 0.0F;
    job_velocity_ = 0.0F;
    job_accel_ = 0.0F;
    advance_s_ = 0.0F;
    fan_ = 0;
    z_mm_ = 0.0F;
    mesh_ = nullptr;
    corrected_ = false;
    z_offset_ = 0.0F;
    z_offset_at_ = 0.0F;
    z_max_mm_ = config.axes[Z].max_mm;
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        const core::AxisConfig& axis = config.axes[a];
        position_[a] = 0;
        steps_per_mm_[a] = axis.steps_per_mm;
        const float rate = MAX_STEP_RATE / axis.steps_per_mm;
        max_speed_[a] = axis.max_speed_mm_s < rate ? axis.max_speed_mm_s : rate;
        max_accel_[a] = axis.max_accel_mm_s2;
    }
    e_steps_per_mm_ = config.extruder_steps_per_mm;
    const float e_rate = MAX_STEP_RATE / e_steps_per_mm_;
    e_max_speed_ =
        config.extruder_max_speed_mm_s < e_rate ? config.extruder_max_speed_mm_s : e_rate;
    e_max_accel_ = config.extruder_max_accel_mm_s2;
    e_max_jump_ = config.extruder_max_jump_mm_s;
    e_rem_ = 0.0F;
}

int32_t Planner::motorZ(int32_t x, int32_t y, float z_mm, float offset_mm) const
{
    float mm = mesh_ == nullptr ? z_mm
                                : mesh_->toMotor(static_cast<float>(x) / steps_per_mm_[0],
                                                 static_cast<float>(y) / steps_per_mm_[1], z_mm);
    // The travel holds for the Z asked for, and a move to its top must not go past it.
    if (offset_mm > 0.0F && mm + offset_mm > z_max_mm_) {
        mm = mm > z_max_mm_ ? mm : z_max_mm_;
    } else {
        mm += offset_mm;
    }
    return static_cast<int32_t>(std::lround(mm * steps_per_mm_[Z]));
}

void Planner::setPosition(const float mm[core::AXIS_COUNT], uint8_t mask, bool raw)
{
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        if ((mask & (1U << a)) != 0) {
            position_[a] = static_cast<int32_t>(std::lround(mm[a] * steps_per_mm_[a]));
        }
    }
    if ((mask & (1U << Z)) != 0) {
        z_mm_ = mm[Z];
        corrected_ = !raw;
        z_offset_at_ = raw ? 0.0F : z_offset_;
        if (corrected_) {
            position_[Z] = motorZ(position_[0], position_[1], z_mm_, z_offset_);
        }
    }
}

void Planner::setLimits(float velocity_mm_s, float accel_mm_s2)
{
    job_velocity_ = velocity_mm_s > 0.0F ? velocity_mm_s : job_velocity_;
    if (accel_mm_s2 > 0.0F) {
        job_accel_ = accel_mm_s2 < MIN_JOB_ACCEL_MM_S2 ? MIN_JOB_ACCEL_MM_S2 : accel_mm_s2;
    }
}

core::Status Planner::addMove(const float target_mm[core::AXIS_COUNT], float e_delta_mm,
                              float feed_mm_s, bool raw)
{
    int32_t target[core::AXIS_COUNT];
    int32_t delta[LANES];
    float length2 = 0.0F;
    bool axes_move = false;
    bool named = false;
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        target[a] = std::isnan(target_mm[a]) // an axis to hold
                        ? position_[a]
                        : static_cast<int32_t>(std::lround(target_mm[a] * steps_per_mm_[a]));
        named = named || !std::isnan(target_mm[a]);
    }
    const float z_mm = std::isnan(target_mm[Z]) ? z_mm_ : target_mm[Z];
    const bool corrected = named && !raw;
    if (corrected) {
        target[Z] = motorZ(target[0], target[1], z_mm, z_offset_);
    }
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        delta[a] = target[a] - position_[a];
        const float mm = static_cast<float>(delta[a]) / steps_per_mm_[a];
        length2 += mm * mm;
        axes_move = axes_move || delta[a] != 0;
    }
    // Without E asked for, the fraction carried stays: a half step must not round into one.
    const float e_exact = e_delta_mm * e_steps_per_mm_ + e_rem_;
    delta[E_LANE] = e_delta_mm == 0.0F ? 0 : static_cast<int32_t>(std::lround(e_exact));
    const float e_rem = e_delta_mm == 0.0F ? e_rem_ : e_exact - static_cast<float>(delta[E_LANE]);
    if (!axes_move && delta[E_LANE] == 0) {
        e_rem_ = e_rem;
        settleZ(z_mm, named, raw, !std::isnan(target_mm[Z]));
        return core::Status::Ok;
    }
    const float length = axes_move ? std::sqrt(length2)
                                   : magnitude(static_cast<float>(delta[E_LANE])) / e_steps_per_mm_;
    // A long move is cut into equal chunks in step space, at integer points, so the sums are
    // exact. The chunks are collinear: the junction rule lets them run at full speed.
    const float chunks_f = std::ceil(length / MAX_BLOCK_MM);
    // Rejected here is "not now" for a line within MAX_LINE_MM; the caller refuses a longer one.
    if (chunks_f > static_cast<float>(CAPACITY - popped_ - count_)) {
        return core::Status::Rejected;
    }
    e_rem_ = e_rem;
    const float e_ratio = axes_move ? e_delta_mm / length : 0.0F;
    const int64_t chunks = chunks_f < 1.0F ? 1 : static_cast<int64_t>(chunks_f);
    int32_t done[LANES] = {};
    for (int64_t c = 1; c <= chunks; ++c) {
        int32_t part[LANES];
        bool moves = false;
        for (uint8_t a = 0; a < LANES; ++a) {
            int32_t upto = static_cast<int32_t>(static_cast<int64_t>(delta[a]) * c / chunks);
            if (corrected && mesh_ != nullptr && a == Z) {
                const float share = static_cast<float>(c) / static_cast<float>(chunks);
                upto = c == chunks ? delta[Z]
                                   : motorZ(position_[0] + done[0], position_[1] + done[1],
                                            z_mm_ + (z_mm - z_mm_) * share,
                                            z_offset_at_ + (z_offset_ - z_offset_at_) * share) -
                                         position_[Z];
            }
            part[a] = upto - done[a];
            done[a] = upto;
            moves = moves || part[a] != 0;
        }
        if (moves) {
            push(part, feed_mm_s, e_ratio, c > 1);
        }
    }
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        position_[a] = target[a];
    }
    settleZ(z_mm, named, raw, !std::isnan(target_mm[Z]));
    return core::Status::Ok;
}

// What `position_` of Z stands for after a move. One that names no axis changes only the number.
void Planner::settleZ(float z_mm, bool named, bool raw, bool z_named)
{
    z_mm_ = z_mm;
    if (named) {
        corrected_ = !raw;
    }
    // A raw move that holds Z, as in the homing of X, leaves the motor with the offset it has.
    if (named && !raw) {
        z_offset_at_ = z_offset_;
    } else if (raw && z_named) {
        z_offset_at_ = 0.0F;
    }
}

void Planner::push(const int32_t delta[LANES], float feed_mm_s, float e_ratio, bool follows)
{
    Block b;
    for (uint8_t a = 0; a < LANES; ++a) {
        b.steps[a] = delta[a];
        b.k_last[a] = delta[a] < 0 ? -delta[a] : delta[a];
    }
    float mm[core::AXIS_COUNT];
    float length2 = 0.0F;
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        mm[a] = static_cast<float>(delta[a]) / steps_per_mm_[a];
        length2 += mm[a] * mm[a];
    }
    const bool e_alone = length2 == 0.0F;
    b.nominal_v = feed_mm_s;
    b.accel = 0.0F;
    b.smooth = advance_s_ > 0.0F;
    b.fan = fan_;
    const bool xy = delta[0] != 0 || delta[1] != 0;
    b.advance_s = xy && e_ratio > 0.0F ? advance_s_ : 0.0F;
    if (e_alone) {
        // The job limits are of the axes: a retraction takes those of the extruder.
        b.length_mm = static_cast<float>(b.k_last[E_LANE]) / e_steps_per_mm_;
        b.nominal_v = e_max_speed_ < b.nominal_v ? e_max_speed_ : b.nominal_v;
        b.accel = e_max_accel_;
    } else {
        b.length_mm = std::sqrt(length2);
        // Each moving axis bounds the path by its own limit over its share of the path.
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            b.unit[a] = mm[a] / b.length_mm;
            const float share = magnitude(b.unit[a]);
            if (share > 0.0F) {
                const float speed = max_speed_[a] / share;
                const float accel = max_accel_[a] / share;
                b.nominal_v = speed < b.nominal_v ? speed : b.nominal_v;
                b.accel = b.accel == 0.0F || accel < b.accel ? accel : b.accel;
            }
        }
        if (job_velocity_ > 0.0F && job_velocity_ < b.nominal_v) {
            b.nominal_v = job_velocity_;
        }
        if (job_accel_ > 0.0F && job_accel_ < b.accel) {
            b.accel = job_accel_;
        }
        // And the extruder, by its limit over its filament in each mm of path.
        const float flow = magnitude(e_ratio);
        if (flow > 0.0F) {
            const float speed = e_max_speed_ / flow;
            const float accel = e_max_accel_ / flow;
            b.nominal_v = speed < b.nominal_v ? speed : b.nominal_v;
            b.accel = accel < b.accel ? accel : b.accel;
        }
    }
    // A segment shorter than the speed would cross in MIN_BLOCK_S is taken slower, so that the
    // parts prepared ahead last long enough for a late pass of the motion task (#130).
    const float slowest = b.length_mm / MIN_BLOCK_S;
    b.nominal_v = b.nominal_v < slowest ? b.nominal_v : slowest;
    b.nominal_v = b.nominal_v < MIN_SPEED_MM_S ? MIN_SPEED_MM_S : b.nominal_v;
    // Not the floor, though, over the extruder: a tiny path under much filament stays slower.
    const float flow_limit = e_max_speed_ / magnitude(e_ratio);
    if (e_ratio != 0.0F && b.nominal_v > flow_limit) {
        b.nominal_v = flow_limit;
    }
    // The chunks of one move of E alone are one straight line.
    if (e_alone && follows) {
        b.max_entry_v2 = b.nominal_v * b.nominal_v;
    }
    // cos is minus the dot product of the travel directions: -1 straight on, +1 a reversal.
    if (have_last_ && !e_alone) {
        float dot = 0.0F;
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            dot += last_unit_[a] * b.unit[a];
        }
        const float cos_theta = -dot;
        const float nominal2 = b.nominal_v * b.nominal_v;
        const float previous2 = last_nominal_ * last_nominal_;
        const float cap = nominal2 < previous2 ? nominal2 : previous2;
        if (cos_theta < -0.999999F) {
            b.max_entry_v2 = cap;
        } else if (cos_theta <= 0.999999F) {
            const float sin_half = std::sqrt(0.5F * (1.0F - cos_theta));
            const float room = 1.0F - sin_half;
            const float v2 =
                room < 1.0e-6F ? cap : b.accel * JUNCTION_DEVIATION_MM * sin_half / room;
            b.max_entry_v2 = v2 < cap ? v2 : cap;
        }
        // The extruder takes a change of flow at once, so the corner is held to its jump.
        const float change = magnitude(e_ratio - last_ratio_);
        if (change > 0.0F) {
            const float v = e_max_jump_ / change;
            b.max_entry_v2 = v * v < b.max_entry_v2 ? v * v : b.max_entry_v2;
        }
    }
    slot(count_) = b;
    ++count_;
    ++pending_;
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        last_unit_[a] = b.unit[a];
    }
    last_nominal_ = b.nominal_v;
    last_ratio_ = e_ratio;
    have_last_ = !e_alone; // the move after one of E alone starts from rest, as it does
    if (pending_ >= PASS_EVERY || count_ < PASS_ALWAYS_BELOW) {
        recalculate(pending_);
        pending_ = 0;
    }
}

// The same result as a full pass, visiting fewer blocks: an append can only raise entry speeds, so
// below the `added` newest blocks, one whose entry already is at the lower of its junction limit
// and what the block before can accelerate to cannot change, nor can any before it.
void Planner::recalculate(uint32_t added)
{
    const uint32_t first_new = count_ > added ? count_ - added : 0;
    uint32_t lo = count_; // the lowest index rewritten
    float exit_v2 = 0.0F;
    for (uint32_t i = count_; i-- > 1;) {
        Block& b = slot(i);
        const Block& previous = slot(i - 1);
        const float forward = previous.entry_v2 + 2.0F * previous.accel * previous.partLength();
        const float cap = b.max_entry_v2 < forward ? b.max_entry_v2 : forward;
        if (i < first_new && b.entry_v2 >= cap) {
            break;
        }
        const float reach = exit_v2 + 2.0F * b.accel * b.partLength();
        b.entry_v2 = b.max_entry_v2 < reach ? b.max_entry_v2 : reach;
        exit_v2 = b.entry_v2;
        lo = i;
    }
    slot(0).entry_v2 = front_lock_v2_;
    for (uint32_t i = lo > 1 ? lo - 1 : 0; i + 1 < count_; ++i) {
        const Block& b = slot(i);
        Block& next = slot(i + 1);
        const float reach = b.entry_v2 + 2.0F * b.accel * b.partLength();
        if (next.entry_v2 > reach) {
            next.entry_v2 = reach;
        }
    }
}

void Planner::consume()
{
    ++popped_;
    --count_;
    pending_ = pending_ < count_ ? pending_ : count_;
}

bool Planner::pop(PlannedBlock& out)
{
    if (braking_) {
        return popBrake(out);
    }
    if (count_ == 0) {
        return false;
    }
    // The blocks of an incomplete batch are planned before planned part runs out: its
    // last block comes to rest, and theirs would each start from rest.
    if (pending_ != 0 && count_ < pending_ + PASS_ALWAYS_BELOW) {
        recalculate(pending_);
        pending_ = 0;
    }
    out.block = slot(0);
    out.v_in = std::sqrt(out.block.entry_v2);
    const float exit_v2 = count_ > 1 ? slot(1).entry_v2 : 0.0F;
    out.v_out = std::sqrt(exit_v2);
    front_lock_v2_ = exit_v2;
    consume();
    return true;
}

bool Planner::popBrake(PlannedBlock& out)
{
    if (count_ == 0 || brake_v_ == 0.0F) {
        brake_v_ = 0.0F;
        return false;
    }
    Block& b = slot(0);
    const float length = b.partLength();
    const float distance = brake_v_ * brake_v_ / (2.0F * b.accel);
    const bool last = count_ == 1;
    out.block = b;
    out.v_in = brake_v_;
    out.block.nominal_v = brake_v_;
    if (distance > length && !last) {
        const float left = brake_v_ * brake_v_ - 2.0F * b.accel * length;
        brake_v_ = left > 0.0F ? std::sqrt(left) : 0.0F; // rounding can leave it under zero
        out.v_out = brake_v_;
        consume();
        return true;
    }
    out.v_out = 0.0F;
    brake_v_ = 0.0F;
    if (distance >= length || (last && length - distance < STOP_SLACK_MM)) {
        consume();
        return true;
    }
    // The stop falls inside the block: it is split at whole steps, and the slot keeps the rest.
    const float u = b.u_begin + distance / b.length_mm;
    bool rest = false;
    for (uint8_t a = 0; a < LANES; ++a) {
        const int32_t n = b.steps[a] < 0 ? -b.steps[a] : b.steps[a];
        int32_t k = static_cast<int32_t>(std::floor(static_cast<float>(n) * u));
        k = k < b.k_first[a] ? b.k_first[a] : (k > b.k_last[a] ? b.k_last[a] : k);
        out.block.k_last[a] = k;
        rest = rest || k < b.k_last[a];
    }
    out.block.u_end = u;
    if (!rest) {
        consume();
        return true;
    }
    b.u_begin = u;
    for (uint8_t a = 0; a < LANES; ++a) {
        b.k_first[a] = out.block.k_last[a];
    }
    return true;
}

void Planner::discard()
{
    head_ = (head_ + popped_ + count_) % CAPACITY;
    popped_ = 0;
    count_ = 0;
    pending_ = 0;
    braking_ = false;
    brake_v_ = 0.0F;
    front_lock_v2_ = 0.0F;
}

void Planner::drop()
{
    for (uint32_t i = 0; i < count_; ++i) {
        const Block& b = slot(i);
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            const int32_t rest = b.k_last[a] - b.k_first[a];
            position_[a] -= b.steps[a] < 0 ? -rest : rest;
        }
    }
    // The offset was perhaps not all put out: the Z told is then the one that the motor stands for
    // with it.
    const float z_mm = motorMm(Z) - z_offset_at_;
    z_mm_ = mesh_ != nullptr && corrected_ ? mesh_->fromMotor(motorMm(0), motorMm(1), z_mm) : z_mm;
    discard();
    have_last_ = false;
    e_rem_ = 0.0F;
}

void Planner::release(uint32_t n)
{
    head_ = (head_ + n) % CAPACITY;
    popped_ -= n;
}

void Planner::brake(uint32_t from, float u, const int32_t k[LANES], float v)
{
    count_ += popped_ - from;
    popped_ = from;
    braking_ = true;
    brake_v_ = v;
    if (count_ == 0) {
        brake_v_ = 0.0F;
        return;
    }
    Block& b = slot(0);
    b.u_begin = u > b.u_begin ? u : b.u_begin;
    for (uint8_t a = 0; a < LANES; ++a) {
        b.k_first[a] = k[a] > b.k_first[a] ? k[a] : b.k_first[a];
    }
}

void Planner::resume()
{
    braking_ = false;
    brake_v_ = 0.0F;
    release(popped_);
    front_lock_v2_ = 0.0F;
    if (count_ > 0) {
        slot(0).entry_v2 = 0.0F;
        recalculate(count_);
    }
    pending_ = 0;
}

} // namespace vertex::motion
