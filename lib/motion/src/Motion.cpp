#include "vertex/motion/Motion.hpp"

#include <cstring>

namespace vertex::motion
{

namespace
{

constexpr uint32_t BUFFER = static_cast<uint32_t>(hal::STEP_BUFFER_BYTES);
constexpr uint64_t NEVER = UINT64_MAX;
constexpr uint32_t DRAINED = static_cast<uint32_t>(hal::STEP_DRAIN_FILLS);
constexpr uint32_t E_SAMPLE = 8'000; // ticks, 4 ms between samples of the smoothed E (ADR 0028)
// Between the count and the position before a step: under 1, so that E at rest ends on its count,
// and over a half, so that noise around one point makes no step there and back.
constexpr float E_THRESHOLD = 0.75F;

} // namespace

void Motion::init(const core::MachineConfig& config, IExtrusionSink* sink)
{
    sink_ = sink;
    e_run_ = false; // of the sink before this one
    planner_.init(config);
    const float e_rate = config.extruder_max_speed_mm_s * config.extruder_steps_per_mm;
    e_gap_ = e_rate > 0.0F ? static_cast<uint32_t>(static_cast<float>(TICK_HZ) / e_rate) : 0U;
    while (requests_.peek(0) != nullptr) {
        requests_.drop();
    }
    z_offset_mm_.store(0.0F);
    restarts_.store(0);
    pause_state_.store(PauseState::None);
    asked_.store(0);
    cutting_.store(false);
    dropping_.store(false);
    last_pause_ticks_.store(0);
    publishFan(0);
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        invert_[a] = config.axes[a].invert_direction;
    }
    resetStream();
}

void Motion::takeSteps(int32_t (&out)[core::AXIS_COUNT])
{
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        const uint32_t total = steps_[a].load(std::memory_order_relaxed);
        out[a] = static_cast<int32_t>(total - steps_taken_[a]); // right across a wrap
        steps_taken_[a] = total;
    }
}

// Only with the output stopped: it writes what the interrupt owns.
void Motion::resetStream()
{
    planner_.discard();
    while (parts_.peek(0) != nullptr) {
        parts_.drop();
    }
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        while (dir_events_[a].peek(0) != nullptr) {
            dir_events_[a].drop();
        }
        axis_free_tick_[a] = 0;
        plan_dir_[a] = 0;
        released_dir_[a] = 0;
        fill_dir_[a] = 0;
        carry_[a] = 0;
        next_allowed_[a] = 0;
    }
    // The first part starts after the buffers that are filled before the output starts.
    cursor_tick_ = RING_TICKS + LEAD_TICKS;
    cursor_frac_q_ = 0;
    last_start_ = 0;
    issued_head_ = 0;
    issued_count_ = 0;
    released_v_out_ = 0.0F;
    fan_waits_ = false;
    epoch_ = 0;
    braking_ = false;
    cut_epoch_.store(0);
    cut_fill_.store(0);
    e_head_ = 0;
    e_count_ = 0;
    e_pending_.store(false);
    if (sink_ != nullptr) {
        sink_->abort(); // no end of the run: the stream it belongs to is gone
    }
    e_run_ = false;
    advance_.reset();
    e_smooth_ = false;
    e_sent_ = 0;
    e_last_ = 0;
    e_from_ = 0;
    planning_.store(false);
    starved_.store(false);
    fills_.store(0);
    quiet_fills_.store(DRAINED);
}

core::Status Motion::submit(const float target_mm[core::AXIS_COUNT], float e_delta_mm,
                            float feed_mm_s, bool raw)
{
    if (requests_.size() >= REQUESTS) {
        return core::Status::Rejected;
    }
    Request r{};
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        r.target_mm[a] = target_mm[a];
    }
    r.e_delta_mm = e_delta_mm;
    r.feed_mm_s = feed_mm_s;
    r.raw = raw;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

core::Status Motion::setMesh(const BedMesh* mesh)
{
    if (!idle()) {
        return core::Status::Rejected;
    }
    Request r{};
    r.set_mesh = true;
    r.mesh = mesh;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

core::Status Motion::setLimits(float velocity_mm_s, float accel_mm_s2)
{
    if (full()) {
        return core::Status::Rejected;
    }
    Request r{};
    r.limits = true;
    r.velocity_mm_s = velocity_mm_s;
    r.accel_mm_s2 = accel_mm_s2;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

core::Status Motion::setPressureAdvance(float seconds)
{
    if (full()) {
        return core::Status::Rejected;
    }
    Request r{};
    r.advance = true;
    r.advance_s = seconds;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

core::Status Motion::setFan(uint8_t duty)
{
    if (full()) {
        return core::Status::Rejected;
    }
    Request r{};
    r.fan = true;
    r.fan_duty = duty;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

core::Status Motion::setPosition(const float mm[core::AXIS_COUNT], uint8_t mask, bool raw)
{
    if (requests_.size() >= REQUESTS) {
        return core::Status::Rejected;
    }
    Request r{};
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        r.target_mm[a] = mm[a];
    }
    r.set_mask = mask;
    r.raw = raw;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

// The output is stopped, so a pause asked of the stream that ends here is over.
void Motion::restart()
{
    pause_state_.store(PauseState::None);
    asked_.store(0);
    cutting_.store(false);
    dropping_.store(false); // a drop not yet taken is of the stream that ends here
    Request r{};
    r.restart = true;
    restarts_.fetch_add(1);
    if (!requests_.push(r)) {
        restarts_.fetch_sub(1); // a restart is already waiting behind the full queue
    }
}

bool Motion::full() const
{
    return requests_.size() >= REQUESTS;
}

void Motion::pause()
{
    if (pause_state_.load() != PauseState::None) {
        return;
    }
    request_fill_.store(fills_.load());
    pause_state_.store(PauseState::Braking); // before the request, so idle() is false at once
    cutting_.store(true);
    asked_.fetch_or(ASK_PAUSE);
}

core::Status Motion::resume()
{
    if (pause_state_.load() != PauseState::Held) {
        return core::Status::Rejected;
    }
    asked_.fetch_or(ASK_RESUME);
    pause_state_.store(PauseState::None); // planning_ stays true while blocks are held
    return core::Status::Ok;
}

core::Status Motion::drop()
{
    if (pause_state_.load() != PauseState::Held) {
        return core::Status::Rejected;
    }
    dropping_.store(true, std::memory_order_release);
    asked_.fetch_or(ASK_DROP);
    return core::Status::Ok;
}

bool Motion::ready() const
{
    return restarts_.load() == 0 && !cutting_.load() && parts_.size() > 0;
}

bool Motion::idle() const
{
    // In the order the work moves: request, planner, part, pulses.
    return pause_state_.load() == PauseState::None && requests_.size() == 0 && !planning_.load() &&
           parts_.size() == 0 && !e_pending_.load() && quiet_fills_.load() >= DRAINED;
}

bool Motion::starved() const
{
    return restarts_.load() == 0 && starved_.load();
}

bool Motion::restartQueued()
{
    for (uint32_t i = 0; const Request* r = requests_.peek(i); ++i) {
        if (r->restart) {
            return true;
        }
    }
    return false;
}

void Motion::takeRequests()
{
    while (const Request* r = requests_.peek(0)) {
        planner_.setZOffset(z_offset_mm_.load()); // after the peek: a move asked for with it has it
        if (r->restart) {
            resetStream();
            restarts_.fetch_sub(1);
        } else if (r->limits) {
            planner_.setLimits(r->velocity_mm_s, r->accel_mm_s2);
        } else if (r->advance) {
            planner_.setPressureAdvance(r->advance_s);
        } else if (r->fan) {
            planner_.setFan(r->fan_duty);
            // A change asked of a move that is braking or held is for now.
            if (pause_state_.load() != PauseState::None) {
                fan_waits_ = false; // or the part that waits would overwrite it
                publishFan(r->fan_duty);
            }
        } else if (r->set_mesh) {
            planner_.setMesh(r->mesh);
        } else if (r->set_mask != 0) {
            planner_.setPosition(r->target_mm, r->set_mask, r->raw);
        } else if (planner_.addMove(r->target_mm, r->e_delta_mm, r->feed_mm_s, r->raw) !=
                   core::Status::Ok) {
            // The planner is full. A move stays at the head until there is room, unless a restart
            // is behind it: then the blocks are dropped anyway.
            if (!restartQueued()) {
                return;
            }
            planner_.discard();
            continue;
        }
        planning_.store(!planner_.empty()); // before the request goes, so idle() never sees neither
        requests_.drop();
    }
}

void Motion::service()
{
    // A load and a store: the motion context is the only writer.
    passes_.store(passes_.load(std::memory_order_relaxed) + 1U, std::memory_order_release);
    takeRequests();
    // A restart still queued comes first: the pause was asked of the stream it starts.
    if (restarts_.load() == 0) {
        const uint32_t asked = asked_.exchange(0);
        if ((asked & ASK_DROP) != 0) {
            while (requests_.peek(0) != nullptr) {
                requests_.drop(); // no restart among them: none is queued here
            }
            planner_.drop();
            braking_ = false;
            for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
                dropped_mm_[a] = planner_.positionMm(a);
            }
            planning_.store(false);
            pause_state_.store(PauseState::None);
            dropping_.store(false, std::memory_order_release);
        }
        if ((asked & ASK_RESUME) != 0) {
            planner_.resume();
            braking_ = false;
        }
        if ((asked & ASK_PAUSE) != 0) {
            cut();
            cutting_.store(false);
        }
    }
    if (!braking_) {
        releaseIssued();
    }
    emitE(); // first: the entries it frees are room for the parts below
    // Parts are prepared up to one ring past the one being written; later ones stay in the
    // planner, where their speeds can still rise.
    for (;;) {
        const uint64_t next_fill = static_cast<uint64_t>(fills_.load()) * BUFFER;
        const uint32_t room = braking_ ? PARTS : PARTS - BRAKE_ROOM;
        if (parts_.size() >= room ||
            (parts_.size() != 0 && last_start_ >= next_fill + RING_TICKS)) {
            break;
        }
        if (!prepare()) {
            break;
        }
    }
    emitE();
    // The state before the requests: a pause asked over a resume not yet taken is not this brake's.
    if (braking_ && planner_.stopped() && parts_.size() == 0 &&
        pause_state_.load() == PauseState::Braking && asked_.load() == 0) {
        finishBrake();
    }
    planning_.store(!planner_.empty());
    followFan();
}

void Motion::publishFan(uint8_t duty)
{
    fan_.store(duty, std::memory_order_relaxed);
}

void Motion::followFan()
{
    // With nothing left to play, what was last asked stands: an M107 after the last move acts.
    if (planner_.empty() && requests_.size() == 0 && parts_.size() == 0 && restarts_.load() == 0) {
        fan_tag_ = planner_.fan();
        fan_waits_ = false;
        publishFan(fan_tag_);
    } else if (fan_waits_ && static_cast<uint64_t>(fills_.load()) * BUFFER >= fan_tick_) {
        fan_waits_ = false;
        publishFan(fan_tag_);
    }
}

bool Motion::prepare()
{
    // A sink that stays full is waited for, and no step of E is lost: a stream still moving
    // starves. A brake has its room past that (E_PARTS).
    // BUG(#339): the spans of an advance keep no room for a brake, which then ends short.
    if (e_count_ >= (braking_ ? E_PARTS : PARTS - BRAKE_ROOM) || (e_smooth_ && !advance_.room())) {
        return false;
    }
    PlannedBlock planned;
    if (!planner_.pop(planned)) {
        return false;
    }
    const uint64_t next_fill = static_cast<uint64_t>(fills_.load()) * BUFFER;
    // After a rest the stream has moved on: start in a buffer that is not being written, with one
    // to spare in case the interrupt runs between this read and the push.
    // The window of a pressure advance moves E half of it before the part starts. An output not
    // started yet plays from tick 0, so a whole ring is ahead of it.
    const uint64_t window = planned.block.smooth ? EAdvance::HALF : 0U;
    const uint64_t ahead = next_fill == 0 ? RING_TICKS : next_fill + BUFFER;
    const uint64_t earliest = ahead + LEAD_TICKS + window;
    if (parts_.size() == 0 && cursor_tick_ < earliest) {
        cursor_tick_ = earliest;
        cursor_frac_q_ = 0;
    }
    Issued record{};
    record.start_tick = cursor_tick_;
    record.frac_q = cursor_frac_q_;
    record.v_in = planned.v_in;
    record.v_out = planned.v_out;
    setupPart(scratch_.timing, planned, cursor_tick_, cursor_frac_q_);
    advanceCursor(cursor_tick_, cursor_frac_q_, scratch_.timing.total_q);
    scratch_.timing.end_tick = cursor_tick_;
    record.end_tick = cursor_tick_;
    last_start_ = scratch_.timing.start_tick;
    const PartTiming& t = scratch_.timing;
    if (planned.block.fan != fan_tag_) {
        if (fan_waits_) {
            publishFan(fan_tag_); // two changes within the lead: the first one is not held back
        }
        fan_before_ = fan_tag_;
        fan_tag_ = planned.block.fan;
        fan_tick_ = t.start_tick;
        fan_waits_ = true;
    }
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        scratch_.k_next[a] = t.k_first[a] + 1;
        scratch_.next_tick[a] =
            scratch_.k_next[a] <= t.k_last[a] ? stepTick(t, a, scratch_.k_next[a]) : NEVER;
    }
    scratch_.epoch = epoch_;
    scheduleDir(scratch_, record); // before the part, so the interrupt never sees one without it
    if (sink_ != nullptr && planned.block.steps[E_LANE] != 0) {
        advance_.add(planned, t.start_tick);
        if (!e_smooth_ && t.k_last[E_LANE] > t.k_first[E_LANE]) {
            if (planned.block.smooth && !smoothPartWaits()) {
                // The window starts half of itself before this part: the parts before it hand
                // nothing over past there, or past what a pause asked now would cut.
                const uint64_t early = t.start_tick - EAdvance::HALF;
                const uint64_t taken = static_cast<uint64_t>(fills_.load() + CUT_FILLS) * BUFFER;
                e_from_ = early > taken ? early : taken;
                for (uint32_t j = 0; j < e_count_; ++j) {
                    if (!ePart(j).smooth && e_from_ < ePart(j).limit) {
                        ePart(j).limit = e_from_;
                    }
                }
            }
            ePart(e_count_) = {t, t.k_first[E_LANE] + 1, NEVER, planned.block.smooth};
            ++e_count_;
        }
        e_pending_.store(true); // before the part, so idle() never sees neither
    }
    (void)parts_.push(scratch_); // room was checked by the caller
    if (!braking_) {
        issued(issued_count_) = record; // a brake is never cut again
        ++issued_count_;
    }
    return true;
}

// The parts the interrupt has dropped: their blocks are not needed any more.
void Motion::releaseIssued()
{
    const uint32_t held = parts_.size();
    if (issued_count_ <= held) {
        return;
    }
    const uint32_t n = issued_count_ - held;
    for (uint32_t i = 0; i < n; ++i) {
        const Issued& r = issued(i);
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            if ((r.dir_mask & (1U << a)) != 0) {
                released_dir_[a] = r.dir_level[a];
            }
        }
        released_v_out_ = r.v_out;
    }
    issued_head_ = (issued_head_ + n) % PARTS;
    issued_count_ -= n;
    planner_.release(n);
}

void Motion::cut()
{
    releaseIssued();
    // With the output not started nothing is out: everything prepared is cut off, and the stream
    // begins as a fresh one. It cannot start before this cut is made, as ready() is false.
    const uint32_t filled = fills_.load();
    const bool started = filled != 0;
    const uint32_t cut_fill = started ? filled + CUT_FILLS : 0;
    const uint64_t at = static_cast<uint64_t>(cut_fill) * BUFFER;
    uint32_t i = 0; // the part the cut falls in, or the next block to pop
    while (i < issued_count_ && issued(i).end_tick < at) {
        ++i;
    }
    CutPoint point{};
    point.v = i > 0 ? issued(i - 1).v_out : released_v_out_;
    if (i < issued_count_) {
        // The same inputs give the same integers as the ones the interrupt reads.
        const Issued& r = issued(i);
        const PlannedBlock planned{planner_.popped(i), r.v_in, r.v_out};
        setupPart(scratch_.timing, planned, r.start_tick, r.frac_q);
        point = cutPart(scratch_.timing, planned, at);
    }
    // The DIR levels as the interrupt will leave them, and no change before the cut is past.
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        uint8_t level = released_dir_[a];
        for (uint32_t j = 0; j < issued_count_; ++j) {
            const Issued& r = issued(j);
            if ((r.dir_mask & (1U << a)) != 0 && r.dir_tick[a] < at) {
                level = r.dir_level[a];
            }
        }
        plan_dir_[a] = level;
        axis_free_tick_[a] = started ? at + PULSE_TICKS + DIR_HOLD_TICKS : 0;
    }
    // A change that waits for a part now cut off is found again when its block is prepared again.
    if (fan_waits_ && fan_tick_ >= at) {
        fan_tag_ = fan_before_;
        fan_waits_ = false;
    }
    // E was handed over no further than this cut, so nothing sent is past it.
    advance_.cut(at);
    for (uint32_t j = 0; j < e_count_; ++j) {
        ePart(j).limit = at < ePart(j).limit ? at : ePart(j).limit;
    }
    // The parts wholly past the cut leave now: the brake needs their room.
    while (e_count_ > 0 &&
           stepTick(ePart(e_count_ - 1).timing, E_LANE, ePart(e_count_ - 1).k_next) >= at) {
        --e_count_;
    }
    // With the parts of the advance cut off, those before hand over to the cut again.
    if (!e_smooth_ && !smoothPartWaits()) {
        for (uint32_t j = 0; j < e_count_; ++j) {
            if (ePart(j).limit == e_from_) {
                ePart(j).limit = at;
            }
        }
    }
    planner_.brake(i, point.u, point.k, point.v);
    braking_ = true;
    issued_count_ = 0;
    ++epoch_;
    cursor_tick_ = started ? at : RING_TICKS + LEAD_TICKS;
    cursor_frac_q_ = 0;
    (void)prepare(); // the brake is there before the old parts are cut off
    if (started && fills_.load() >= cut_fill) {
        starved_.store(true); // too late: the buffer of the cut is taken, the count is lost
        return;
    }
    cut_fill_.store(cut_fill, std::memory_order_relaxed);
    cut_epoch_.store(epoch_, std::memory_order_release);
}

bool Motion::smoothPartWaits()
{
    for (uint32_t j = 0; j < e_count_; ++j) {
        if (ePart(j).smooth) {
            return true;
        }
    }
    return false;
}

// The times of the E steps, up to where a pause asked now would cut: the lead of the sink over the
// play is that much, and nothing it took is ever recalled.
void Motion::emitE()
{
    const uint64_t horizon = static_cast<uint64_t>(fills_.load() + CUT_FILLS) * BUFFER;
    while (!e_smooth_ && e_count_ > 0) {
        EPart& p = ePart(0);
        if (p.smooth) {
            // The parts before are out: from here the profile is what is followed, and every part
            // after is in it.
            e_smooth_ = true;
            e_time_ = e_from_ > e_last_ ? e_from_ : e_last_;
            e_value_ = advance_.value(e_time_, e_sent_);
            e_count_ = 0;
            break;
        }
        const int32_t last = p.timing.k_last[E_LANE];
        uint64_t ticks[E_BATCH];
        uint32_t n = 0;
        int32_t k = p.k_next;
        bool waits = false;
        while (k <= last && n < E_BATCH) {
            const uint64_t tick = stepTick(p.timing, E_LANE, k);
            if (tick >= p.limit) {
                k = last + 1; // cut off by a pause
                break;
            }
            if (tick >= horizon) {
                waits = true;
                break;
            }
            ticks[n++] = tick;
            ++k;
        }
        if (n > 0) {
            if (sink_->push(ticks, n, p.timing.dir[E_LANE]) != core::Status::Ok) {
                return;
            }
            e_run_ = true;
            e_sent_ += p.timing.dir[E_LANE] * static_cast<int32_t>(n);
            e_last_ = ticks[n - 1U];
        }
        p.k_next = k;
        if (k > last) {
            e_head_ = (e_head_ + 1U) % E_PARTS;
            --e_count_;
        } else if (waits) {
            return;
        }
    }
    if (e_smooth_) {
        emitSmooth(horizon);
        return;
    }
    e_pending_.store(false);
    if (eOver()) {
        endERun();
    }
}

// Nothing is left to prepare: E rests where the last part ends.
bool Motion::eOver() const
{
    return braking_ ? planner_.stopped() && parts_.size() == 0
                    : planner_.empty() && requests_.size() == 0;
}

// The steps of the smoothed profile, where it crosses them, sampled up to the horizon. The window
// looks half of itself ahead: the parts are prepared a ring past the one being written, so that is
// known. After a cut the profile ahead is another, and E goes from where it is to the new one.
void Motion::emitSmooth(uint64_t horizon)
{
    const bool over = eOver();
    uint64_t limit = horizon;
    // A brake that has stopped is prepared to its end. With no room for more spans, what is past
    // the last one is taken as rest.
    const bool prepared = braking_ ? planner_.stopped() : over;
    if (!prepared && advance_.room()) {
        const uint64_t known = cursor_tick_ > EAdvance::HALF ? cursor_tick_ - EAdvance::HALF : 0;
        limit = known < limit ? known : limit;
    }
    // Whole samples alone: each end of one is a change of speed that a segment of the stream has to
    // follow. A shorter one is the last, which reaches past all that is left.
    const bool last_one = prepared && limit >= advance_.end() + EAdvance::HALF;
    while (e_time_ < limit && (limit - e_time_ >= E_SAMPLE || last_one)) {
        const uint64_t next = limit - e_time_ > E_SAMPLE ? e_time_ + E_SAMPLE : limit;
        const float value = advance_.value(next, e_sent_);
        const int8_t dir = value < 0.0F ? -1 : 1;
        const float from = static_cast<float>(dir) * e_value_;
        const float to = static_cast<float>(dir) * value;
        uint64_t ticks[E_BATCH];
        uint32_t n = 0;
        uint64_t last = e_last_;
        while (n < E_BATCH && to >= static_cast<float>(n) + E_THRESHOLD) {
            const float at = static_cast<float>(n) + E_THRESHOLD - from;
            float share = to > from ? at / (to - from) : 0.0F;
            share = share < 0.0F ? 0.0F : (share > 1.0F ? 1.0F : share);
            uint64_t tick =
                e_time_ + static_cast<uint64_t>(share * static_cast<float>(next - e_time_));
            // A jump of the profile is taken no faster than the extruder can step.
            tick = tick < last + e_gap_ ? last + e_gap_ : tick;
            if (tick >= limit) {
                break; // the rest of it at the next call: nothing is sent past the horizon
            }
            ticks[n++] = tick;
            last = tick;
        }
        if (n > 0) {
            if (sink_->push(ticks, n, dir) != core::Status::Ok) {
                return;
            }
            e_run_ = true;
            e_sent_ += dir * static_cast<int32_t>(n);
            e_last_ = last;
        }
        const float taken = static_cast<float>(dir) * static_cast<float>(n);
        if (n == E_BATCH && to - static_cast<float>(n) >= E_THRESHOLD) {
            e_value_ -= taken; // the rest of this sample at the next turn of the loop
            continue;
        }
        e_value_ = value - taken;
        e_time_ = next;
    }
    advance_.forget(e_time_ > EAdvance::HALF ? e_time_ - EAdvance::HALF : 0);
    if (over && e_time_ >= advance_.end() + EAdvance::HALF && e_value_ < E_THRESHOLD &&
        e_value_ > -E_THRESHOLD) {
        e_smooth_ = false;
        e_pending_.store(false);
        endERun();
    }
}

void Motion::endERun()
{
    if (e_run_) {
        e_run_ = false;
        sink_->endRun();
    }
}

// The interrupt has put out the whole brake.
void Motion::finishBrake()
{
    const uint64_t request = static_cast<uint64_t>(request_fill_.load()) * BUFFER;
    last_pause_ticks_.store(static_cast<uint32_t>(cursor_tick_ - request));
    // Every event has been played: the levels planned are the levels of the lines, at rest.
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        released_dir_[a] = plan_dir_[a];
    }
    released_v_out_ = 0.0F;
    // Only over Braking: the state context may have dropped the move since the caller looked.
    PauseState expected = PauseState::Braking;
    if (planner_.empty() && requests_.size() == 0) {
        planner_.resume(); // nothing left to hold
        braking_ = false;
        planning_.store(false);
        pause_state_.compare_exchange_strong(expected, PauseState::None);
    } else {
        planning_.store(true);
        pause_state_.compare_exchange_strong(expected, PauseState::Held);
    }
}

void Motion::scheduleDir(const Prepared& part, Issued& record)
{
    const PartTiming& t = part.timing;
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        if (t.k_last[a] <= t.k_first[a]) {
            continue;
        }
        const uint8_t level = (t.dir[a] > 0) != invert_[a] ? 1U : 0U;
        if (plan_dir_[a] != level) {
            // As soon as the hold of the last step allows, and never later than the setup of the
            // first one: a reversal from rest has milliseconds between the two.
            uint64_t tick = axis_free_tick_[a];
            const uint64_t first = part.next_tick[a];
            if (first < tick + DIR_SETUP_TICKS) {
                tick = first - DIR_SETUP_TICKS;
            }
            (void)dir_events_[a].push(DirEvent{tick, part.epoch, level});
            record.dir_tick[a] = tick;
            record.dir_level[a] = level;
            record.dir_mask = static_cast<uint8_t>(record.dir_mask | (1U << a));
            plan_dir_[a] = level;
        }
        axis_free_tick_[a] = t.end_tick + PULSE_TICKS + DIR_HOLD_TICKS;
    }
}

void Motion::fillThunk(void* self, uint8_t* buffer)
{
    static_cast<Motion*>(self)->fill(buffer);
}

void Motion::fill(uint8_t* buffer)
{
    const uint32_t count = fills_.load(std::memory_order_relaxed);
    const uint64_t b0 = static_cast<uint64_t>(count) * BUFFER;
    const uint64_t b1 = b0 + BUFFER;
    fills_.store(count + 1U); // before the parts are read: this buffer is taken
    // The parts seen now have their DIR events in the queues already.
    const uint32_t parts = parts_.size();
    const uint32_t epoch = cut_epoch_.load(std::memory_order_acquire);
    const uint64_t cut = static_cast<uint64_t>(cut_fill_.load(std::memory_order_relaxed)) * BUFFER;
    bool pulsed = false;

    // The levels the buffer starts with, in one memset: a loop for each lane cost 30 us a buffer
    // with no edge to write (#20).
    uint8_t levels = 0;
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        if (fill_dir_[a] != 0) {
            levels = static_cast<uint8_t>(levels | dirLane(a));
        }
    }
    std::memset(buffer, levels, BUFFER);

    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        const uint8_t dir_bit = dirLane(a);
        // Only the stretches that differ from the memset are written, each byte at most once, so
        // that the cost does not grow with the number of turns in a buffer.
        const bool base = fill_dir_[a] != 0;
        uint32_t from = 0;
        for (const DirEvent* e = dir_events_[a].peek(0); e != nullptr; e = dir_events_[a].peek(0)) {
            if (e->epoch < epoch && e->tick >= cut) {
                dir_events_[a].drop(); // of a part the pause cut off
                continue;
            }
            if (e->tick >= b1) {
                break;
            }
            const uint32_t at = e->tick > b0 ? static_cast<uint32_t>(e->tick - b0) : 0;
            if ((fill_dir_[a] != 0) != base) {
                for (uint32_t i = from; i < at; ++i) {
                    buffer[i] = static_cast<uint8_t>(buffer[i] ^ dir_bit);
                }
            }
            from = at;
            fill_dir_[a] = e->level;
            dir_events_[a].drop();
        }
        if ((fill_dir_[a] != 0) != base) {
            for (uint32_t i = from; i < BUFFER; ++i) {
                buffer[i] = static_cast<uint8_t>(buffer[i] ^ dir_bit);
            }
        }

        // The rest of a pulse that began in the previous buffer.
        for (uint32_t i = 0; i < carry_[a]; ++i) {
            buffer[i] = static_cast<uint8_t>(buffer[i] | stepLane(a));
            pulsed = true;
        }
        carry_[a] = 0;
    }

    for (uint32_t i = 0; i < parts; ++i) {
        Prepared& p = *parts_.peek(i);
        // By the time as computed: a step pushed later still counts as before the cut.
        const uint64_t limit = p.epoch < epoch ? cut : NEVER;
        // E has no lane here, and the stream is not quiet while it is still to be played.
        if (p.timing.k_last[E_LANE] > p.timing.k_first[E_LANE] &&
            p.timing.start_tick < (limit < b1 ? limit : b1)) {
            pulsed = true;
        }
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            const uint8_t step_bit = stepLane(a);
            const int32_t first = p.k_next[a];
            while (p.k_next[a] <= p.timing.k_last[a] && p.next_tick[a] < limit) {
                uint64_t s = p.next_tick[a];
                if (s < next_allowed_[a]) {
                    s = next_allowed_[a]; // one tick low between two pulses
                }
                if (s < b0) {
                    s = b0; // late: better than lost
                }
                if (s >= b1) {
                    break;
                }
                const uint32_t at = static_cast<uint32_t>(s - b0);
                for (uint32_t j = at; j < at + PULSE_TICKS; ++j) {
                    if (j < BUFFER) {
                        buffer[j] = static_cast<uint8_t>(buffer[j] | step_bit);
                    } else {
                        ++carry_[a];
                    }
                }
                pulsed = true;
                next_allowed_[a] = s + PULSE_TICKS + 1;
                ++p.k_next[a];
                if (p.k_next[a] <= p.timing.k_last[a]) {
                    p.next_tick[a] = stepTick(p.timing, a, p.k_next[a]);
                }
            }
            // By the direction the part asks for, not by the DIR bytes: a wrong DIR shows.
            const bool high = (p.timing.dir[a] > 0) != invert_[a];
            const int32_t placed = high ? p.k_next[a] - first : first - p.k_next[a];
            steps_[a].store(steps_[a].load(std::memory_order_relaxed) +
                                static_cast<uint32_t>(placed),
                            std::memory_order_relaxed);
        }
    }

    if (pulsed) {
        quiet_fills_.store(0); // before the parts go, so idle() never sees neither
    } else {
        const uint32_t quiet = quiet_fills_.load(std::memory_order_relaxed);
        if (quiet < DRAINED) {
            quiet_fills_.store(quiet + 1U);
        }
    }

    for (uint32_t i = 0; i < parts; ++i) {
        const Prepared& p = *parts_.peek(0);
        const bool cut_off = p.epoch < epoch;
        const uint64_t limit = cut_off ? cut : NEVER;
        bool done = (p.timing.end_tick < limit ? p.timing.end_tick : limit) <= b1;
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            done = done && (p.k_next[a] > p.timing.k_last[a] || p.next_tick[a] >= limit);
        }
        if (!done) {
            break;
        }
        if (!cut_off && p.timing.ends_moving && parts_.size() == 1) {
            starved_.store(true);
        }
        parts_.drop();
    }
}

} // namespace vertex::motion
