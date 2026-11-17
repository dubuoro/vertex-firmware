#include "planner.h"

#include <cmath>

namespace vertex::spike
{

namespace
{
float absf(float x)
{
    return x < 0.0F ? -x : x;
}
int32_t absi(int32_t x)
{
    return x < 0 ? -x : x;
}
}  // namespace

Profile makeProfile(float length, float v_in, float v_nom, float v_out, float a)
{
    Profile p;
    p.v_in = v_in;
    p.v_out = v_out;
    p.a = a;
    const float two_a = 2.0F * a;
    const float vfloor = v_in > v_out ? v_in : v_out;
    if (v_nom < vfloor) {
        v_nom = vfloor;  // a square root can leave the entry speed one ulp above the limit
    }
    float d_acc = (v_nom * v_nom - v_in * v_in) / two_a;
    float d_dec = (v_nom * v_nom - v_out * v_out) / two_a;
    if (d_acc < 0.0F) {
        d_acc = 0.0F;
    }
    if (d_dec < 0.0F) {
        d_dec = 0.0F;
    }
    if (d_acc + d_dec <= length) {
        p.v_pk = v_nom;
        p.d_acc = d_acc;
        p.d_dec = d_dec;
        p.d_cru = length - d_acc - d_dec;
    } else {
        // Triangle: the peak is where the acceleration from v_in meets the deceleration to v_out.
        const float pk2 = (two_a * length + v_in * v_in + v_out * v_out) * 0.5F;
        const float vmax = v_in > v_out ? v_in : v_out;
        float pk = std::sqrt(pk2);
        if (pk < vmax) {
            pk = vmax;
        }
        p.v_pk = pk;
        float da = (pk * pk - v_in * v_in) / two_a;
        if (da < 0.0F) {
            da = 0.0F;
        }
        if (da > length) {
            da = length;
        }
        p.d_acc = da;
        p.d_dec = length - da;
        p.d_cru = 0.0F;
    }
    p.t_acc = (p.v_pk - v_in) / a;
    p.t_dec = (p.v_pk - v_out) / a;
    p.t_cru = p.d_cru > 0.0F ? p.d_cru / p.v_pk : 0.0F;
    return p;
}

void Planner::init(const PlannerConfig& config)
{
    config_ = config;
    if (config_.depth > MAX_DEPTH) {
        config_.depth = MAX_DEPTH;
    }
    clear();
    for (int a = 0; a < AXES; ++a) {
        pos_steps_[a] = 0;
    }
    pos_e_ = 0;
    ops_.clear();
}

void Planner::clear()
{
    head_ = 0;
    count_ = 0;
    held_reserve_ = 0;
    have_last_ = false;
    front_lock_v2_ = 0.0F;
    adds_since_recalc_ = 0;
}

void Planner::discardQueue()
{
    head_ = 0;
    count_ = 0;
    front_lock_v2_ = 0.0F;
}

void Planner::setPositionSteps(const int32_t steps[AXES])
{
    for (int a = 0; a < AXES; ++a) {
        pos_steps_[a] = steps[a];
    }
}

Status Planner::addMove(const float target_mm[AXES], float e_mm, float feed)
{
    int32_t delta[AXES];
    bool any = false;
    int32_t target_steps[AXES];
    for (int a = 0; a < AXES; ++a) {
        target_steps[a] = static_cast<int32_t>(std::lround(target_mm[a] * STEPS_PER_MM));
        delta[a] = target_steps[a] - pos_steps_[a];
        any = any || delta[a] != 0;
    }
    if (!any) {
        return Status::ZeroLength;
    }
    const int32_t e_target = static_cast<int32_t>(std::lround(e_mm * config_.e_steps_per_mm));
    const int32_t e_delta = e_target - pos_e_;

    // Splitting a long move into equal chunks in step space (integer cut points, so the sums
    // are exact). The chunks are collinear: the junction rule lets them run at full speed.
    float len2 = 0.0F;
    for (int a = 0; a < AXES; ++a) {
        const float d = static_cast<float>(delta[a]) / STEPS_PER_MM;
        len2 += d * d;
    }
    const float length = std::sqrt(len2);
    size_t chunks = 1;
    if (config_.max_block_mm > 0.0F && length > config_.max_block_mm) {
        chunks = static_cast<size_t>(std::ceil(length / config_.max_block_mm));
    }
    if (count_ + chunks > limit()) {
        return Status::QueueFull;
    }
    int32_t done[AXES] = {};
    int32_t e_done = 0;
    for (size_t c = 1; c <= chunks; ++c) {
        int32_t part[AXES];
        for (int a = 0; a < AXES; ++a) {
            const int32_t upto = static_cast<int32_t>(
                (static_cast<int64_t>(delta[a]) * static_cast<int64_t>(c)) /
                static_cast<int64_t>(chunks));
            part[a] = upto - done[a];
            done[a] = upto;
        }
        const int32_t e_upto = static_cast<int32_t>(
            (static_cast<int64_t>(e_delta) * static_cast<int64_t>(c)) /
            static_cast<int64_t>(chunks));
        const int32_t e_part = e_upto - e_done;
        e_done = e_upto;
        bool nonzero = false;
        for (int a = 0; a < AXES; ++a) {
            nonzero = nonzero || part[a] != 0;
        }
        if (!nonzero) {
            continue;
        }
        const Status st = pushSteps(part, e_part, feed);
        if (st != Status::Ok) {
            return st;
        }
    }
    for (int a = 0; a < AXES; ++a) {
        pos_steps_[a] = target_steps[a];
    }
    pos_e_ = e_target;
    return Status::Ok;
}

Status Planner::pushSteps(const int32_t delta[AXES], int32_t e_delta, float feed)
{
    Block b;
    float len2 = 0.0F;
    float mm[AXES];
    for (int a = 0; a < AXES; ++a) {
        b.steps[a] = delta[a];
        b.k_first[a] = 0;
        b.k_last[a] = absi(delta[a]);
        mm[a] = static_cast<float>(delta[a]) / STEPS_PER_MM;
        len2 += mm[a] * mm[a];
    }
    b.e_steps = e_delta;
    b.length_mm = std::sqrt(len2);
    ops_.fsqrt += 1;
    float max_u = 0.0F;
    for (int a = 0; a < AXES; ++a) {
        b.unit[a] = mm[a] / b.length_mm;
        max_u = absf(b.unit[a]) > max_u ? absf(b.unit[a]) : max_u;
    }
    ops_.fdiv += 3;
    // Speed limit from the step rate of the busiest axis (R), then the requested feed.
    const float rate_limit = config_.max_axis_rate / (STEPS_PER_MM * max_u);
    b.nominal_v = feed < rate_limit ? feed : rate_limit;
    b.accel = config_.accel;
    ops_.fdiv += 1;

    // Junction deviation. cos_theta is minus the dot product of the two travel directions, so a
    // straight continuation is -1 and a reversal is +1.
    float max_entry_v2 = 0.0F;
    if (have_last_) {
        float dot = 0.0F;
        for (int a = 0; a < AXES; ++a) {
            dot += last_unit_[a] * b.unit[a];
        }
        ops_.fmul += 3;
        const float cos_theta = -dot;
        const float nom2 = b.nominal_v * b.nominal_v;
        const float prev2 = last_nominal_ * last_nominal_;
        const float cap = nom2 < prev2 ? nom2 : prev2;
        if (cos_theta < -0.999999F) {
            max_entry_v2 = cap;
        } else if (cos_theta > 0.999999F) {
            max_entry_v2 = 0.0F;
        } else {
            const float sin_half = std::sqrt(0.5F * (1.0F - cos_theta));
            ops_.fsqrt += 1;
            const float denom = 1.0F - sin_half;
            if (denom < 1.0e-6F) {
                max_entry_v2 = cap;
            } else {
                max_entry_v2 = config_.accel * config_.junction_dev * sin_half / denom;
                ops_.fdiv += 1;
                ops_.fmul += 2;
                if (max_entry_v2 > cap) {
                    max_entry_v2 = cap;
                }
            }
        }
    }
    b.max_entry_v2 = max_entry_v2;
    b.entry_v2 = 0.0F;
    if (count_ >= limit()) {
        return Status::QueueFull;
    }
    slot(count_) = b;
    ++count_;
    for (int a = 0; a < AXES; ++a) {
        last_unit_[a] = b.unit[a];
    }
    last_nominal_ = b.nominal_v;
    have_last_ = true;
    ++ops_.adds;
    if (++adds_since_recalc_ < config_.recalc_every) {
        return Status::Ok;
    }
    adds_since_recalc_ = 0;
    if (config_.incremental) {
        recalculateTail();
    } else {
        recalculate();
    }
    return Status::Ok;
}

// Same result as recalculate() after an append, visiting fewer blocks. An append can only raise
// the entry speeds (the old last block used to exit at zero), so a block whose entry is already
// at min(its junction limit, what the block before it can accelerate to) cannot change, and
// neither can any block before it: the backward pass stops there and the forward pass starts
// after it. The equivalence with recalculate() is checked bit for bit in test F.
void Planner::recalculateTail()
{
    size_t lo = count_;  // lowest index whose entry speed is rewritten
    float exit_v2 = 0.0F;
    for (size_t i = count_; i-- > 1;) {
        Block& b = slot(i);
        const Block& prev = slot(i - 1);
        const float fwd = prev.entry_v2 + 2.0F * prev.accel * prev.partLength();
        const float cap = b.max_entry_v2 < fwd ? b.max_entry_v2 : fwd;
        if (b.entry_v2 >= cap) {
            break;
        }
        const float reach = exit_v2 + 2.0F * b.accel * b.partLength();
        ops_.fmul += 4;
        b.entry_v2 = b.max_entry_v2 < reach ? b.max_entry_v2 : reach;
        exit_v2 = b.entry_v2;
        lo = i;
        ++ops_.backward_visits;
    }
    for (size_t i = lo - 1; i + 1 < count_; ++i) {
        const Block& b = slot(i);
        Block& next = slot(i + 1);
        const float reach = b.entry_v2 + 2.0F * b.accel * b.partLength();
        ops_.fmul += 4;
        if (next.entry_v2 > reach) {
            next.entry_v2 = reach;
        }
        ++ops_.forward_visits;
    }
}

void Planner::recalculate()
{
    // Backward pass: the speed each block may enter at so that it can still slow to the speed
    // the next one enters at. The last block leaves at zero (nothing is known after it).
    float exit_v2 = 0.0F;
    for (size_t i = count_; i-- > 1;) {
        Block& b = slot(i);
        const float reach = exit_v2 + 2.0F * b.accel * b.partLength();
        ops_.fmul += 4;
        b.entry_v2 = b.max_entry_v2 < reach ? b.max_entry_v2 : reach;
        exit_v2 = b.entry_v2;
        ++ops_.backward_visits;
    }
    slot(0).entry_v2 = front_lock_v2_;
    // Forward pass: the speed a block can actually reach starting from the one before it.
    for (size_t i = 0; i + 1 < count_; ++i) {
        const Block& b = slot(i);
        Block& next = slot(i + 1);
        const float reach = b.entry_v2 + 2.0F * b.accel * b.partLength();
        ops_.fmul += 4;
        if (next.entry_v2 > reach) {
            next.entry_v2 = reach;
        }
        ++ops_.forward_visits;
    }
}

bool Planner::pop(PlannedBlock& out)
{
    if (count_ == 0) {
        return false;
    }
    Block& b = slot(0);
    out.block = b;
    out.v_in = std::sqrt(b.entry_v2);
    float exit_v2 = 0.0F;
    if (count_ > 1) {
        exit_v2 = slot(1).entry_v2;
    }
    out.v_out = std::sqrt(exit_v2);
    ops_.fsqrt += 2;
    front_lock_v2_ = exit_v2;
    head_ = (head_ + 1) % CAPACITY;
    --count_;
    ++ops_.pops;
    return true;
}

Status Planner::pushFront(const Block& block)
{
    if (count_ >= CAPACITY) {
        return Status::QueueFull;
    }
    head_ = (head_ + CAPACITY - 1) % CAPACITY;
    ++count_;
    slot(0) = block;
    slot(0).entry_v2 = 0.0F;
    front_lock_v2_ = 0.0F;
    recalculate();
    return Status::Ok;
}

}  // namespace vertex::spike
