#include "vertex/motion/Motion.hpp"

#include <cstring>

namespace vertex::motion
{

namespace
{

constexpr uint32_t BUFFER = static_cast<uint32_t>(hal::STEP_BUFFER_BYTES);
constexpr uint64_t NEVER = UINT64_MAX;
constexpr uint32_t DRAINED = static_cast<uint32_t>(hal::STEP_DRAIN_FILLS);

} // namespace

void Motion::init(const core::MachineConfig& config)
{
    planner_.init(config);
    while (requests_.peek(0) != nullptr) {
        requests_.drop();
    }
    restarts_.store(0);
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        invert_[a] = config.axes[a].invert_direction;
    }
    resetStream();
}

// Only with the output stopped: it writes what the interrupt owns.
void Motion::resetStream()
{
    PlannedBlock discarded;
    while (planner_.pop(discarded)) {
    }
    while (parts_.peek(0) != nullptr) {
        parts_.drop();
    }
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        while (dir_events_[a].peek(0) != nullptr) {
            dir_events_[a].drop();
        }
        axis_free_tick_[a] = 0;
        plan_dir_[a] = 0;
        fill_dir_[a] = 0;
        carry_[a] = 0;
        next_allowed_[a] = 0;
    }
    // The first part starts after the buffers that are filled before the output starts.
    cursor_tick_ = RING_TICKS + LEAD_TICKS;
    cursor_frac_q_ = 0;
    last_start_ = 0;
    planning_.store(false);
    starved_.store(false);
    fills_.store(0);
    quiet_fills_.store(DRAINED);
}

core::Status Motion::submit(const float target_mm[core::AXIS_COUNT], float feed_mm_s)
{
    if (requests_.size() >= REQUESTS) {
        return core::Status::Rejected;
    }
    Request r{};
    for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
        r.target_mm[a] = target_mm[a];
    }
    r.feed_mm_s = feed_mm_s;
    return requests_.push(r) ? core::Status::Ok : core::Status::Rejected;
}

void Motion::restart()
{
    Request r{};
    r.restart = true;
    restarts_.fetch_add(1);
    if (!requests_.push(r)) {
        restarts_.fetch_sub(1); // a restart is already waiting behind the full queue
    }
}

bool Motion::ready() const
{
    return restarts_.load() == 0 && parts_.size() > 0;
}

bool Motion::idle() const
{
    // In the order the work moves: request, planner, part, pulses.
    return requests_.size() == 0 && !planning_.load() && parts_.size() == 0 &&
           quiet_fills_.load() >= DRAINED;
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
        if (r->restart) {
            resetStream();
            restarts_.fetch_sub(1);
        } else if (planner_.addMove(r->target_mm, r->feed_mm_s) != core::Status::Ok) {
            // The planner is full. A move stays at the head until there is room, unless a restart
            // is behind it: then the blocks are dropped anyway.
            if (!restartQueued()) {
                return;
            }
            PlannedBlock discarded;
            while (planner_.pop(discarded)) {
            }
            continue;
        }
        planning_.store(!planner_.empty()); // before the request goes, so idle() never sees neither
        requests_.drop();
    }
}

void Motion::service()
{
    takeRequests();
    // Parts are prepared up to one ring past the one being written; later ones stay in the
    // planner, where their speeds can still rise.
    for (;;) {
        const uint64_t next_fill = static_cast<uint64_t>(fills_.load()) * BUFFER;
        const bool none = parts_.size() == 0;
        if (parts_.size() >= PARTS || (!none && last_start_ >= next_fill + RING_TICKS)) {
            break;
        }
        PlannedBlock planned;
        if (!planner_.pop(planned)) {
            break;
        }
        // After a rest the stream has moved on: start in a buffer that is not being written, with
        // one to spare in case the interrupt runs between this read and the push.
        const uint64_t earliest = next_fill + BUFFER + LEAD_TICKS;
        if (none && cursor_tick_ < earliest) {
            cursor_tick_ = earliest;
            cursor_frac_q_ = 0;
        }
        setupPart(scratch_.timing, planned, cursor_tick_, cursor_frac_q_);
        advanceCursor(cursor_tick_, cursor_frac_q_, scratch_.timing.total_q);
        scratch_.timing.end_tick = cursor_tick_;
        last_start_ = scratch_.timing.start_tick;
        const PartTiming& t = scratch_.timing;
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            scratch_.k_next[a] = t.k_first[a] + 1;
            scratch_.next_tick[a] =
                scratch_.k_next[a] <= t.k_last[a] ? stepTick(t, a, scratch_.k_next[a]) : NEVER;
        }
        scheduleDir(scratch_);       // before the part, so the interrupt never sees one without it
        (void)parts_.push(scratch_); // room was checked above
    }
    planning_.store(!planner_.empty());
}

void Motion::scheduleDir(const Prepared& part)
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
            (void)dir_events_[a].push(DirEvent{tick, level});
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
        for (const DirEvent* e = dir_events_[a].peek(0); e != nullptr && e->tick < b1;
             e = dir_events_[a].peek(0)) {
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
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            const uint8_t step_bit = stepLane(a);
            while (p.k_next[a] <= p.timing.k_last[a]) {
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
        bool done = p.timing.end_tick <= b1;
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            done = done && p.k_next[a] > p.timing.k_last[a];
        }
        if (!done) {
            break;
        }
        if (p.timing.ends_moving && parts_.size() == 1) {
            starved_.store(true);
        }
        parts_.drop();
    }
}

} // namespace vertex::motion
