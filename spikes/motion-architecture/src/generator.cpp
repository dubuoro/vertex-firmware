#include "generator.h"

#include <cmath>
#include <cstring>

namespace vertex::spike
{

namespace
{
constexpr Tick NEVER = UINT64_MAX;
constexpr float Q32F = 4294967296.0F;

int32_t clampI(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

bool hasSteps(const Block& b)
{
    for (int a = 0; a < AXES; ++a) {
        if (b.k_last[a] > b.k_first[a]) {
            return true;
        }
    }
    return false;
}
}  // namespace

void Generator::init(Planner* planner, FillMode mode)
{
    planner_ = planner;
    mode_ = mode;
    for (int a = 0; a < AXES; ++a) {
        placed_[a] = 0;
        placed_signed_[a] = 0;
    }
    late_ = 0;
    spacing_violations_ = 0;
    dir_violations_ = 0;
    window_overflows_ = 0;
    window_max_ = 0;
    window_stall_ticks_ = 0;
    dir_overflows_ = 0;
    held_count_ = 0;
    inject_count_ = 0;
    inject_head_ = 0;
    paused_ = false;
    ops_.clear();
    restart(0);
}

void Generator::restart(Tick tick)
{
    next_fill_tick_ = tick;
    cursor_tick_ = tick;
    cursor_frac_q_ = 0;
    restart_tick_ = tick;
    window_head_ = 0;
    window_count_ = 0;
    continuing_ = false;
    for (int a = 0; a < AXES; ++a) {
        fill_dir_[a] = 0;
        fill_valid_[a] = false;
        plan_dir_[a] = 0;
        plan_valid_[a] = false;
        dir_head_[a] = 0;
        dir_count_[a] = 0;
        axis_free_tick_[a] = tick;
        carry_[a] = 0;
        have_last_[a] = false;
        last_start_[a] = 0;
    }
}

void Generator::abortAll(Tick restart_tick)
{
    window_count_ = 0;
    window_head_ = 0;
    inject_count_ = 0;
    inject_head_ = 0;
    held_count_ = 0;
    paused_ = false;
    planner_->clear();
    restart(restart_tick);
}

void Generator::pushDir(int a, Tick tick, uint8_t level)
{
    if (dir_count_[a] >= DIR_QUEUE) {
        ++dir_overflows_;
        return;
    }
    dir_q_[a][(dir_head_[a] + dir_count_[a]) % DIR_QUEUE] = DirEvent{tick, level};
    ++dir_count_[a];
}

void Generator::scheduleDir(ActivePart& ap)
{
    for (int a = 0; a < AXES; ++a) {
        if (ap.t.k_last[a] <= ap.t.k_first[a]) {
            continue;
        }
        const uint8_t want = ap.t.dir[a] > 0 ? 1U : 0U;
        if (!plan_valid_[a] || plan_dir_[a] != want) {
            Tick c = axis_free_tick_[a] > restart_tick_ ? axis_free_tick_[a] : restart_tick_;
            const Tick first = ap.next_tick[a];
            if (first < c + DIR_SETUP_TICKS) {
                // The gap between the last step in the old direction and the first in the new
                // one is shorter than hold + setup. Setup is kept, hold is broken, and counted.
                ++dir_violations_;
                c = first >= DIR_SETUP_TICKS ? first - DIR_SETUP_TICKS : 0;
            }
            if (dir_count_[a] > 0) {
                const Tick last = dir_q_[a][(dir_head_[a] + dir_count_[a] - 1) % DIR_QUEUE].tick;
                if (c < last) {
                    c = last;
                }
            }
            pushDir(a, c, want);
            plan_dir_[a] = want;
            plan_valid_[a] = true;
        }
        axis_free_tick_[a] = ap.t.end_tick + PULSE_TICKS + DIR_HOLD_TICKS;
    }
}

bool Generator::loadOne(Tick b0)
{
    if (window_count_ >= WINDOW) {
        return false;
    }
    PlannedBlock pb;
    if (inject_count_ > 0) {
        pb = inject_[inject_head_];
        inject_head_ = (inject_head_ + 1) % INJECT_CAP;
        --inject_count_;
    } else if (paused_ || !planner_->pop(pb)) {
        return false;
    }
    if (window_count_ == 0 && !continuing_) {
        const Tick min_start = b0 + LEAD_TICKS;
        if (cursor_tick_ < min_start) {
            if (cursor_tick_ < b0) {
                window_stall_ticks_ += b0 - cursor_tick_;
            }
            cursor_tick_ = min_start;
            cursor_frac_q_ = 0;
        }
    }
    continuing_ = false;
    ActivePart& ap = window_[(window_head_ + window_count_) % WINDOW];
    ap.orig = pb;
    setupPart(ap.t, pb, cursor_tick_, cursor_frac_q_, ops_);
    advanceCursor(cursor_tick_, cursor_frac_q_, ap.t.total_q);
    ops_.i64other += 4;
    ap.t.end_tick = cursor_tick_;
    for (int a = 0; a < AXES; ++a) {
        ap.k_next[a] = ap.t.k_first[a] + 1;
        ap.next_tick[a] = ap.k_next[a] <= ap.t.k_last[a]
                              ? stepTick(ap.t, a, ap.k_next[a], mode_, ops_)
                              : NEVER;
    }
    scheduleDir(ap);
    if (hook_ != nullptr) {
        hook_(hook_ctx_, ap.t);
    }
    ++window_count_;
    return true;
}

void Generator::prepare(size_t size)
{
    const Tick b0 = next_fill_tick_;
    const Tick b1 = b0 + size;
    while (window_count_ < WINDOW && (window_count_ == 0 || cursor_tick_ < b1)) {
        if (!loadOne(b0)) {
            break;
        }
    }
}

void Generator::fill(uint8_t* buf, size_t size)
{
    const Tick b0 = next_fill_tick_;
    const Tick b1 = b0 + size;
    ++ops_.buffers;
    ops_.i64other += 2;

    prepare(size);
    if (window_count_ > window_max_) {
        window_max_ = window_count_;
    }
    if (window_count_ >= WINDOW && cursor_tick_ < b1 && (inject_count_ > 0 || !planner_->empty())) {
        ++window_overflows_;
    }

    std::memset(buf, 0, size);

    // DIR lane, from the levels carried in and the events that fall inside the buffer.
    for (int a = 0; a < AXES; ++a) {
        const uint8_t bit = static_cast<uint8_t>(1U << static_cast<unsigned>(DIR_SHIFT + a));
        uint8_t level = fill_dir_[a];
        size_t seg = 0;
        while (dir_count_[a] > 0 && dir_q_[a][dir_head_[a]].tick < b1) {
            const DirEvent ev = dir_q_[a][dir_head_[a]];
            dir_head_[a] = (dir_head_[a] + 1) % DIR_QUEUE;
            --dir_count_[a];
            const size_t off = ev.tick > b0 ? static_cast<size_t>(ev.tick - b0) : 0;
            if (level != 0) {
                for (size_t i = seg; i < off; ++i) {
                    buf[i] |= bit;
                }
            }
            seg = off > seg ? off : seg;
            level = ev.level;
            fill_valid_[a] = true;
        }
        if (level != 0) {
            for (size_t i = seg; i < size; ++i) {
                buf[i] |= bit;
            }
        }
        fill_dir_[a] = level;
    }

    // Pulse tails carried over from the previous buffer.
    for (int a = 0; a < AXES; ++a) {
        if (carry_[a] != 0) {
            const uint8_t bit = static_cast<uint8_t>(1U << static_cast<unsigned>(a));
            const size_t n = carry_[a] < size ? carry_[a] : size;
            for (size_t i = 0; i < n; ++i) {
                buf[i] |= bit;
            }
            carry_[a] -= static_cast<uint32_t>(n);
        }
    }

    // Steps of every loaded part whose time falls inside the buffer.
    for (size_t pi = 0; pi < window_count_; ++pi) {
        ActivePart& ap = window_[(window_head_ + pi) % WINDOW];
        for (int a = 0; a < AXES; ++a) {
            const uint8_t bit = static_cast<uint8_t>(1U << static_cast<unsigned>(a));
            while (ap.k_next[a] <= ap.t.k_last[a]) {
                Tick s = ap.next_tick[a];
                ops_.i64other += 1;  // compare against the buffer end
                if (s >= b1) {
                    break;
                }
                Tick min_ok = b0;
                if (have_last_[a] && last_start_[a] + PULSE_TICKS + 1 > min_ok) {
                    min_ok = last_start_[a] + PULSE_TICKS + 1;
                }
                if (s < min_ok) {
                    if (s < b0) {
                        ++late_;
                    } else {
                        ++spacing_violations_;
                    }
                    s = min_ok;
                    if (s >= b1) {
                        ap.next_tick[a] = s;
                        break;
                    }
                }
                const size_t off = static_cast<size_t>(s - b0);
                ops_.i64other += 1;
                const size_t end = off + PULSE_TICKS;
                const size_t stop = end < size ? end : size;
                for (size_t i = off; i < stop; ++i) {
                    buf[i] |= bit;
                }
                if (end > size) {
                    carry_[a] = static_cast<uint32_t>(end - size);
                }
                last_start_[a] = s;
                have_last_[a] = true;
                ++placed_[a];
                placed_signed_[a] += ap.t.dir[a];
                ++ap.k_next[a];
                ap.next_tick[a] = ap.k_next[a] <= ap.t.k_last[a]
                                      ? stepTick(ap.t, a, ap.k_next[a], mode_, ops_)
                                      : NEVER;
            }
        }
    }

    // Retire parts that are done: all steps placed and the part's time is over.
    while (window_count_ > 0) {
        const ActivePart& ap = window_[window_head_];
        bool done = ap.t.end_tick <= b1;
        for (int a = 0; a < AXES && done; ++a) {
            done = ap.k_next[a] > ap.t.k_last[a];
        }
        if (!done) {
            break;
        }
        window_head_ = (window_head_ + 1) % WINDOW;
        --window_count_;
    }
    next_fill_tick_ = b1;
}

Status Generator::pause(PauseReport* rep)
{
    if (paused_ || inject_count_ > 0) {
        return Status::Busy;
    }
    const Tick hold = next_fill_tick_;
    const float f = static_cast<float>(TICK_HZ);
    float a_p = pause_decel_ > 0.0F ? pause_decel_ : planner_->config().accel;

    // The path from the hold tick on: the rest of the part in progress, then the parts that were
    // loaded ahead, then the planner queue.
    static Block seq[HELD_CAP];
    size_t n = 0;
    float v = 0.0F;
    bool first = true;
    for (size_t pi = 0; pi < window_count_; ++pi) {
        const ActivePart& ap = window_[(window_head_ + pi) % WINDOW];
        bool all_placed = true;
        for (int a = 0; a < AXES; ++a) {
            all_placed = all_placed && ap.k_next[a] > ap.t.k_last[a];
        }
        if (all_placed && ap.t.end_tick <= hold) {
            continue;
        }
        if (n >= HELD_CAP) {
            return Status::QueueFull;
        }
        Block b = ap.orig.block;
        if (first && ap.t.start_tick <= hold) {
            float off = static_cast<float>(hold - ap.t.start_tick) -
                        static_cast<float>(ap.t.frac_q) / Q32F;
            const float total = (ap.t.prof.t_acc + ap.t.prof.t_cru + ap.t.prof.t_dec);
            float tau = off / f;
            if (tau > total) {
                tau = total;
            }
            const ProfileState st = profileAt(ap.t.prof, tau);
            const float len = b.partLength();
            float fr = len > 0.0F ? st.s / len : 1.0F;
            fr = fr > 1.0F ? 1.0F : (fr < 0.0F ? 0.0F : fr);
            b.u_begin = b.u_begin + fr * (b.u_end - b.u_begin);
            for (int a = 0; a < AXES; ++a) {
                b.k_first[a] = clampI(ap.k_next[a] - 1, b.k_first[a], b.k_last[a]);
            }
            v = st.v;
        }
        first = false;
        seq[n++] = b;
    }
    for (size_t i = 0; i < planner_->size(); ++i) {
        if (n >= HELD_CAP) {
            return Status::QueueFull;
        }
        seq[n++] = planner_->at(i);
    }

    const float v_hold = v;
    // Nothing but these three is touched before the reset below, so a failure clears them and
    // leaves the generator as it was (#48).
    const auto fail = [this]() {
        held_count_ = 0;
        inject_count_ = 0;
        inject_head_ = 0;
        return Status::QueueFull;
    };
    // Controlled deceleration along the path.
    held_count_ = 0;
    inject_head_ = 0;
    inject_count_ = 0;
    float decel_mm = 0.0F;
    size_t j = 0;
    // Block-boundary pause (#20): the machine stops at the end of the first block (the rest of
    // the part in progress counts as one) that is at least the stop distance away, braking at
    // the constant rate that makes it end there at zero, which is never above `a_p`.
    const bool at_boundary = pause_at_boundary_ && v > 0.01F && n > 0;
    size_t jb = n > 0 ? n - 1 : 0;
    if (at_boundary) {
        const float need = v * v / (2.0F * a_p);
        float cum = 0.0F;
        for (size_t k = 0; k < n; ++k) {
            cum += seq[k].partLength();
            jb = k;
            if (cum >= need) {
                break;
            }
        }
        if (cum > 0.0F) {
            a_p = v * v / (2.0F * cum);
        }
    }
    if (v > 0.01F) {
        for (; j < n; ++j) {
            const float len = seq[j].partLength();
            const float stop = v * v / (2.0F * a_p);
            PlannedBlock pb;
            pb.block = seq[j];
            pb.v_in = v;
            pb.block.nominal_v = v;
            const bool last = j + 1 == n;
            if ((at_boundary && j == jb && len > 0.0F) ||
                (stop >= len * 0.999999F && len > 0.0F && (last || stop <= len))) {
                // The whole block is the stop (or the path ends before the stop distance).
                pb.v_out = 0.0F;
                pb.block.accel = v * v / (2.0F * len);
                inject_[inject_count_++] = pb;
                decel_mm += len;
                ++j;
                break;
            }
            if (stop < len) {
                const float fr = stop / len;
                const float u_stop = seq[j].u_begin + fr * (seq[j].u_end - seq[j].u_begin);
                Block rem = seq[j];
                pb.block.u_end = u_stop;
                for (int a = 0; a < AXES; ++a) {
                    const int32_t n_a = seq[j].steps[a] < 0 ? -seq[j].steps[a] : seq[j].steps[a];
                    const int32_t ks = static_cast<int32_t>(std::floor(static_cast<float>(n_a) * u_stop));
                    pb.block.k_last[a] = clampI(ks, seq[j].k_first[a], seq[j].k_last[a]);
                    rem.k_first[a] = pb.block.k_last[a];
                }
                rem.u_begin = u_stop;
                pb.v_out = 0.0F;
                pb.block.accel = a_p;
                inject_[inject_count_++] = pb;
                decel_mm += stop;
                ++j;
                if (hasSteps(rem)) {
                    held_[held_count_++] = rem;
                }
                break;
            }
            // The block is crossed while still moving.
            const float v2 = v * v - 2.0F * a_p * len;
            pb.v_out = v2 > 0.0F ? std::sqrt(v2) : 0.0F;
            pb.block.accel = a_p;
            inject_[inject_count_++] = pb;
            decel_mm += len;
            v = pb.v_out;
            if (inject_count_ >= INJECT_CAP) {
                return fail();
            }
        }
    }
    for (; j < n; ++j) {
        if (held_count_ >= HELD_CAP) {
            return fail();
        }
        if (hasSteps(seq[j]) || seq[j].partLength() > 0.0F) {
            held_[held_count_++] = seq[j];
        }
    }

    // Resume pushes every held block back into an empty planner, so more than it holds would
    // pause for good (#48). The window of parts loaded ahead is what can push a full planner over.
    if (held_count_ > Planner::CAPACITY) {
        return fail();
    }

    // Reset the generator to "nothing loaded" at the hold tick. The direction state goes back to
    // what the stream carries, and events scheduled by the parts that were dropped are forgotten.
    window_head_ = 0;
    window_count_ = 0;
    for (int a = 0; a < AXES; ++a) {
        dir_head_[a] = 0;
        dir_count_[a] = 0;
        plan_dir_[a] = fill_dir_[a];
        plan_valid_[a] = fill_valid_[a];
        axis_free_tick_[a] = have_last_[a] ? last_start_[a] + PULSE_TICKS + DIR_HOLD_TICKS
                                          : restart_tick_;
    }
    cursor_tick_ = hold;
    cursor_frac_q_ = 0;
    continuing_ = true;
    paused_ = true;
    planner_->discardQueue();
    planner_->setHeldReserve(held_count_);
    if (rep != nullptr) {
        rep->hold_tick = hold;
        rep->speed_at_hold = v_hold;
        rep->decel_mm = decel_mm;
        rep->decel_parts = inject_count_;
        rep->held_blocks = held_count_;
    }
    return Status::Ok;
}

Status Generator::resume()
{
    if (!paused_ || !stopped()) {
        return Status::Busy;
    }
    // Checked first so that a failure changes nothing: pushFront cannot be undone (#48).
    if (planner_->size() + held_count_ > Planner::CAPACITY) {
        return Status::QueueFull;
    }
    for (size_t i = held_count_; i > 0; --i) {
        const Status st = planner_->pushFront(held_[i - 1]);
        if (st != Status::Ok) {
            return st;
        }
    }
    held_count_ = 0;
    planner_->setHeldReserve(0);
    paused_ = false;
    continuing_ = false;
    return Status::Ok;
}

}  // namespace vertex::spike
