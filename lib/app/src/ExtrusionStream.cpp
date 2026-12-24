#include "vertex/app/ExtrusionStream.hpp"

#include "vertex/core/assertion.hpp"
#include "vertex/proto/Messages.hpp"

namespace vertex::app
{

namespace
{

// Steps wait this long to share a segment. The lead of the sink over the play is about 34 ms.
constexpr core::Ticks HOLD(20'000); // 10 ms
// With a pass every 1 ms, no gap between frames of a run passes 5 ms (extrusion §2).
constexpr core::Ticks BEAT_AFTER(8'000);
constexpr uint64_t ANCHOR_EVERY = 200'000; // stream ticks, 100 ms
// A pass leaves room in the transmit queue for SYNC, the hello and an ESTOP.
constexpr uint32_t FRAMES_PER_PASS = 4;
constexpr uint64_t LONE_STEP_GAP = 1'000; // ticks, of the anchor before a single step

} // namespace

core::Status ExtrusionStream::push(const uint64_t* ticks, uint32_t count, int8_t dir)
{
    VERTEX_ASSERT(count > 0 && count <= BATCH);
    if (queue_.size() >= QUEUE - 1U) {
        return core::Status::Rejected;
    }
    for (uint32_t i = 0; i < count; ++i) {
        scratch_.ticks[i] = ticks[i];
    }
    scratch_.epoch = epoch_.load(std::memory_order_relaxed);
    scratch_.count = static_cast<uint8_t>(count);
    scratch_.dir = dir;
    (void)queue_.push(scratch_); // there is room: the state context only takes
    return core::Status::Ok;
}

// The entry push() leaves free takes this one: an end always follows steps that were taken.
void ExtrusionStream::endRun()
{
    scratch_.epoch = epoch_.load(std::memory_order_relaxed);
    scratch_.count = 0;
    (void)queue_.push(scratch_);
}

void ExtrusionStream::abort()
{
    epoch_.store(epoch_.load(std::memory_order_relaxed) + 1U, std::memory_order_release);
}

void ExtrusionStream::clear()
{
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
    while (const Batch* b = queue_.peek(0)) {
        if (static_cast<int32_t>(b->epoch - epoch) < 0) {
            queue_.drop(); // of a stream that was aborted
            continue;
        }
        // Before start() the steps wait here; one of a newer epoch waits for the next pass.
        if (b->epoch != epoch || !started_ || ended_) {
            return;
        }
        if (b->count == 0) {
            ended_ = true;
            queue_.drop();
            return;
        }
        if (count_ > 0 && b->dir != dir_) {
            turned_ = true;
            return;
        }
        if (count_ + b->count > STEPS) {
            return;
        }
        if (count_ == 0) {
            since_ = now;
            dir_ = b->dir;
        }
        for (uint32_t i = 0; i < b->count; ++i) {
            steps_[count_++] = b->ticks[i];
        }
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
    if (count_ > 0 && (ended_ || turned_ || count_ + BATCH > STEPS || !(now - since_ < HOLD))) {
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
