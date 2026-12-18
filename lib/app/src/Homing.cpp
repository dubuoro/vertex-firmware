#include "vertex/app/Homing.hpp"

#include "vertex/motion/Planner.hpp"

namespace vertex::app
{

core::Status Homing::begin(const core::MachineConfig& config, uint8_t axis_mask)
{
    active_ = false;
    pending_ = static_cast<uint8_t>(axis_mask & ((1U << core::AXIS_COUNT) - 1U));
    if (pending_ == 0) {
        return core::Status::Rejected;
    }
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const core::AxisConfig& a = config.axes[axis];
        // The longest leg is the fast approach, over the whole travel. A planner that refuses a
        // line even empty would leave it at the head of the queue (#127).
        if ((pending_ & (1U << axis)) != 0 &&
            a.max_mm - a.min_mm + MARGIN_MM > motion::Planner::MAX_LINE_MM) {
            pending_ = 0;
            return core::Status::TravelLimitsRange;
        }
    }
    config_ = &config;
    phase_ = Phase::Next;
    active_ = true;
    return core::Status::Ok;
}

Homing::Outcome Homing::fail()
{
    active_ = false;
    pending_ = 0;
    return Outcome::Failed;
}

Homing::Outcome Homing::run(Leg& leg, Phase phase, float start, float target, float feed,
                            bool approach)
{
    phase_ = phase;
    leg = {start, target, feed, approach};
    return Outcome::Run;
}

// The fast speed is capped by the speed of the axis: the stop on a trigger has no deceleration.
float Homing::fastFeed() const
{
    const core::AxisConfig& a = config_->axes[axis_];
    return a.homing_fast_mm_s < a.max_speed_mm_s ? a.homing_fast_mm_s : a.max_speed_mm_s;
}

Homing::Outcome Homing::fast(Leg& leg)
{
    const core::AxisConfig& a = config_->axes[axis_];
    // The position of an axis not yet homed is not known: it is taken to be at the far end.
    return run(leg, Phase::Fast, a.max_mm, a.min_mm - MARGIN_MM, fastFeed(), true);
}

Homing::Outcome Homing::advance(const hal::IEndStops& stops, Leg& leg)
{
    if (!active_) {
        return Outcome::Finished;
    }
    switch (phase_) {
    case Phase::Next:
        if (pending_ == 0) {
            active_ = false;
            return Outcome::Finished;
        }
        axis_ = 0;
        while ((pending_ & (1U << axis_)) == 0) {
            ++axis_;
        }
        pending_ = static_cast<uint8_t>(pending_ & ~(1U << axis_));
        if (stops.pressed(axis_)) {
            const core::AxisConfig& b = config_->axes[axis_];
            // The switch is taken to be at the reference, and the axis is moved off it.
            return run(leg, Phase::BackOff, b.min_mm, b.min_mm + b.homing_retract_mm, fastFeed(),
                       false);
        }
        return fast(leg);
    case Phase::BackOff:
        return stops.pressed(axis_) ? fail() : fast(leg);
    case Phase::Fast: {
        if (!stops.fired()) {
            return fail();
        }
        const core::AxisConfig& a = config_->axes[axis_];
        return run(leg, Phase::Retract, a.min_mm, a.min_mm + a.homing_retract_mm, fastFeed(),
                   false);
    }
    case Phase::Retract: {
        // A pressed switch gives no edge: the slow approach would run into the stop.
        if (stops.pressed(axis_)) {
            return fail();
        }
        const core::AxisConfig& a = config_->axes[axis_];
        return run(leg, Phase::Slow, a.min_mm + a.homing_retract_mm, a.min_mm - MARGIN_MM,
                   a.homing_slow_mm_s, true);
    }
    case Phase::Slow:
        if (!stops.fired()) {
            return fail();
        }
        phase_ = Phase::Next;
        return Outcome::AxisHomed;
    }
    return fail();
}

} // namespace vertex::app
