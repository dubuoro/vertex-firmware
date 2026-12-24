#include "vertex/app/ExtrusionStream.hpp"

#include "vertex/core/assertion.hpp"
#include "vertex/proto/Messages.hpp"

namespace vertex::app
{

namespace
{

// Steps wait this long to share a segment. The lead of the sink over the play is 30 to 34 ms.
constexpr core::Ticks HOLD(20'000); // 10 ms
// With a pass every 1 ms, no gap between frames of a run passes 5 ms (extrusion §2).
constexpr core::Ticks BEAT_AFTER(8'000);
constexpr uint64_t ANCHOR_EVERY = 200'000; // stream ticks, 100 ms
// The controller queues 8 frames: two stay free for the FOLLOW_UP and the hello of the next pass.
constexpr uint32_t FRAMES_PER_PASS = 6;
constexpr uint64_t LONE_STEP_GAP = 1'000; // ticks, of the anchor before a single step

} // namespace

core::Status ExtrusionStream::push(const uint64_t* ticks, uint32_t count, int8_t dir)
{
    VERTEX_ASSERT(count > 0 && count <= BATCH);
    if (queue_.size() + count > QUEUE - 1U) {
        return core::Status::Rejected;
    }
    const uint64_t tag = static_cast<uint64_t>(epoch_.load(std::memory_order_relaxed) & EPOCH_MASK)
                             << EPOCH_SHIFT |
                         (dir < 0 ? REVERSE : 0U);
    for (uint32_t i = 0; i < count; ++i) {
        (void)queue_.push(tag | (ticks[i] & TICK_MASK)); // there is room: the consumer only takes
    }
    return core::Status::Ok;
}

// The entry push() leaves free takes this one: an end always follows steps that were taken.
void ExtrusionStream::endRun()
{
    const uint32_t epoch = epoch_.load(std::memory_order_relaxed) & EPOCH_MASK;
    (void)queue_.push(static_cast<uint64_t>(epoch) << EPOCH_SHIFT | END);
}

void ExtrusionStream::abort()
{
    epoch_.store(epoch_.load(std::memory_order_relaxed) + 1U, std::memory_order_release);
}

// A run that is dropped still owes the toolhead its end: without it the deadline there expires.
void ExtrusionStream::clear()
{
    end_owed_ = end_owed_ || run_ ||
                (waiting_ && proto::classify(frame_) == proto::MessageType::StepAnchor &&
                 proto::anchorEnd(frame_));
    count_ = 0;
    turned_ = false;
    ended_ = false;
    waiting_ = false;
    run_ = false;
    anchored_ = false;
}

void ExtrusionStream::start(core::Tick at)
{
    clear();
    start_ = at;
    started_ = true;
}

void ExtrusionStream::halt()
{
    clear();
    end_owed_ = false; // a halt is part of a stop
    started_ = false;
    while (queue_.peek(0) != nullptr) {
        queue_.drop();
    }
}

void ExtrusionStream::take(core::Tick now)
{
    const uint32_t epoch = epoch_.load(std::memory_order_acquire);
    if (epoch != held_epoch_) {
        clear();
        held_epoch_ = epoch;
    }
    turned_ = false;
    while (const uint64_t* at = queue_.peek(0)) {
        const uint64_t entry = *at;
        // How far behind the entry's epoch is, in the bits it has.
        const uint32_t behind = (epoch - static_cast<uint32_t>(entry >> EPOCH_SHIFT)) & EPOCH_MASK;
        if (behind != 0 && behind <= EPOCH_MASK / 2U) {
            queue_.drop(); // of a stream that was aborted
            continue;
        }
        // Before start() the steps wait here; one of a newer epoch waits for the next pass.
        if (behind != 0 || !started_ || ended_) {
            return;
        }
        if ((entry & END) != 0U) {
            ended_ = true;
            queue_.drop();
            return;
        }
        const int8_t dir = (entry & REVERSE) != 0U ? -1 : 1;
        if (count_ > 0 && dir != dir_) {
            turned_ = true;
            return;
        }
        if (count_ == STEPS) {
            return;
        }
        if (count_ == 0) {
            since_ = now;
            dir_ = dir;
        }
        steps_[count_++] = entry & TICK_MASK;
        queue_.drop();
    }
}

// The virtual previous step of steps_[0].
void ExtrusionStream::anchor(hal::CanFrame& out)
{
    const uint64_t first = steps_[0];
    uint64_t gap = count_ > 1 ? steps_[1] - first : LONE_STEP_GAP;
    gap = gap < proto::MIN_STEP_INTERVAL ? proto::MIN_STEP_INTERVAL : gap;
    gap = gap > proto::MAX_STEP_INTERVAL ? proto::MAX_STEP_INTERVAL : gap;
    gap = gap > first ? first : gap;
    anchor_tick_ = first - gap;
    anchor_dir_ = dir_;
    anchored_ = true;
    replay_.anchor(anchor_tick_);
    out = proto::makeStepAnchor(static_cast<uint32_t>(start_.count() + anchor_tick_), false);
}

bool ExtrusionStream::build(core::Tick now, hal::CanFrame& out)
{
    if (end_owed_) {
        end_owed_ = false;
        out = proto::makeStepAnchor(0, true); // the toolhead reads no time in an end
        return true;
    }
    if (count_ == 0 && ended_) {
        ended_ = false;
        if (run_) {
            run_ = false;
            anchored_ = false;
            const uint64_t last = replay_.phase >> 16U;
            out = proto::makeStepAnchor(static_cast<uint32_t>(start_.count() + last), true);
            return true;
        }
    }
    if (count_ > 0 && (ended_ || turned_ || count_ == STEPS || !(now - since_ < HOLD))) {
        if (!run_) {
            run_ = true;
            anchored_ = false;
            out = proto::makeResume();
            return true;
        }
        const int64_t gap =
            static_cast<int64_t>(steps_[0] << 16U) - static_cast<int64_t>(replay_.phase);
        if (!anchored_ || dir_ != anchor_dir_ ||
            gap < static_cast<int64_t>(proto::MIN_STEP_INTERVAL) << 16 ||
            gap > static_cast<int64_t>(proto::MAX_STEP_INTERVAL) << 16 ||
            steps_[0] - anchor_tick_ >= ANCHOR_EVERY) {
            anchor(out);
            return true;
        }
        // A segment ends where the next anchor is due.
        uint32_t n = 1;
        while (n < count_ && steps_[n] - anchor_tick_ < ANCHOR_EVERY) {
            ++n;
        }
        proto::Segment segment;
        const uint32_t taken = proto::encodeSegment(replay_, steps_, n, dir_ < 0, segment);
        count_ -= taken;
        for (uint32_t i = 0; i < count_; ++i) {
            steps_[i] = steps_[i + taken];
        }
        out = proto::makeStepSegment(segment);
        return true;
    }
    if (run_ && !(now - sent_at_ < BEAT_AFTER)) {
        out = proto::makeStepBeat();
        return true;
    }
    return false;
}

void ExtrusionStream::poll(core::Tick now, hal::ICanBus& can)
{
    for (uint32_t i = 0; i < FRAMES_PER_PASS; ++i) {
        take(now);
        if (!started_) {
            return;
        }
        if (!waiting_) {
            if (!build(now, frame_)) {
                return;
            }
            waiting_ = true;
        }
        if (can.send(frame_) != core::Status::Ok) {
            return;
        }
        waiting_ = false;
        sent_at_ = now;
    }
}

} // namespace vertex::app
