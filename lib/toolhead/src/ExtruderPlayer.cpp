#include "vertex/toolhead/ExtruderPlayer.hpp"

namespace vertex::toolhead
{

void ExtruderPlayer::stop()
{
    stopped_.store(true);
    armed_.store(false);
    timer_.stopSteps();
    timer_.clearDeadline();
}

void ExtruderPlayer::fail(proto::StreamStop reason)
{
    if (!stopped_.load()) {
        // A loss of the driver that still waits for the bus is not replaced by what follows it.
        if (report_.load() != static_cast<uint8_t>(proto::StreamStop::DriverLost)) {
            report_.store(static_cast<uint8_t>(reason));
        }
        stop();
    }
}

void ExtruderPlayer::driverLost()
{
    driver_ready_ = false;
    // Stopped first: an interrupt of the stream must not put its own reason over this one.
    stop();
    report_.store(static_cast<uint8_t>(proto::StreamStop::DriverLost));
}

bool ExtruderPlayer::owed(proto::StreamStop& reason) const
{
    const uint8_t held = report_.load();
    reason = static_cast<proto::StreamStop>(held);
    return held != 0;
}

void ExtruderPlayer::frame(const hal::CanFrame& f, const proto::ClockEstimator& map, core::Tick now)
{
    const proto::MessageType type = proto::classify(f);
    if (type == proto::MessageType::Resume) {
        if (stopped_.load()) {
            // No step is armed: what a stop left is thrown away here.
            Entry old;
            while (queue_.pop(old)) {
            }
            replay_ = {};
            stopped_.store(false);
        }
    } else if (stopped_.load()) {
        return;
    }
    if (type == proto::MessageType::StepAnchor && proto::anchorEnd(f)) {
        timer_.clearDeadline();
        return;
    }
    if (!driver_ready_ &&
        (type == proto::MessageType::StepAnchor || type == proto::MessageType::StepSegment)) {
        fail(proto::StreamStop::NoDriver);
        return;
    }
    const uint32_t at = static_cast<uint32_t>(now.count());
    const uint32_t due = f.rx_tick + DEADLINE;
    if (static_cast<int32_t>(due - at) <= 0) {
        fail(proto::StreamStop::Deadline);
        return;
    }
    timer_.setDeadline(due);
    Entry entry;
    if (type == proto::MessageType::StepAnchor) {
        if (!map.locked()) {
            fail(proto::StreamStop::MapNotLocked);
            return;
        }
        entry.is_anchor = true;
        entry.anchor = map.map().toToolhead(map.extend(proto::anchorTick(f), now)).count();
    } else if (type == proto::MessageType::StepSegment) {
        entry.segment = proto::segmentOf(f);
    } else {
        return;
    }
    if (!queue_.push(entry)) {
        fail(proto::StreamStop::QueueFull);
        return;
    }
    if (queue_.size() > stats_.max) {
        stats_.max = queue_.size();
    }
    // Read after the push: an interrupt that takes this entry leaves a step armed.
    if (!entry.is_anchor && !armed_.load()) {
        ++stats_.dry;
    }
    arm(at);
}

void ExtruderPlayer::arm(uint32_t now)
{
    if (armed_.load()) {
        return;
    }
    // Set first: the deadline may stop the player at any point from here, and what its stop()
    // clears must not be set again after it.
    armed_.store(true);
    hal::StepAt first;
    if (!nextStep(now, first)) {
        return; // which has cleared it
    }
    timer_.step(first);
    if (stopped_.load()) {
        timer_.stopSteps(); // the deadline came in between
    }
}

bool ExtruderPlayer::nextStep(uint32_t now, hal::StepAt& out)
{
    if (stopped_.load() || latch_.tripped()) {
        armed_.store(false);
        return false;
    }
    while (replay_.left == 0) {
        Entry entry;
        if (!queue_.pop(entry)) {
            armed_.store(false);
            return false;
        }
        if (entry.is_anchor) {
            replay_.anchor(entry.anchor);
        } else {
            replay_.load(entry.segment);
            reverse_ = entry.segment.reverse;
        }
    }
    const uint32_t tick = static_cast<uint32_t>(replay_.next());
    if (static_cast<int32_t>(now - tick) > static_cast<int32_t>(LATE)) {
        fail(proto::StreamStop::LateStep);
        return false;
    }
    out = {tick, reverse_};
    return true;
}

} // namespace vertex::toolhead
