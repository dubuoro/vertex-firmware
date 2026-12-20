#include "vertex/gcode/Interpreter.hpp"

namespace vertex::gcode
{

void Interpreter::apply(Command& command, const float (&position_mm)[AXES])
{
    if (command.type == CommandType::Absolute) {
        relative_ = false;
    } else if (command.type == CommandType::Relative) {
        relative_ = true;
    } else if (command.type == CommandType::SpeedFactor) {
        factor_ = command.percent / 100.0F;
    }
    for (uint8_t axis = 0; axis < AXES; ++axis) {
        if ((command.axis_mask & (1U << axis)) == 0) {
            continue;
        }
        if (command.type == CommandType::SetOffset) {
            offset_mm_[axis] = position_mm[axis] - command.value_mm[axis];
        } else if (command.type == CommandType::Move) {
            command.value_mm[axis] += relative_ ? position_mm[axis] : offset_mm_[axis];
        }
    }
    if (command.type != CommandType::Move) {
        return;
    }
    // A feed that is not positive is refused by the mover, and does not replace the last good one.
    if (command.has_feed && command.feed_mm_min > 0.0F) {
        feed_mm_min_ = command.feed_mm_min;
    } else if (!command.has_feed && feed_mm_min_ > 0.0F) {
        command.has_feed = true;
        command.feed_mm_min = feed_mm_min_;
    }
    command.feed_mm_min *= factor_;
}

void Interpreter::clearOffset(uint8_t axis_mask)
{
    for (uint8_t axis = 0; axis < AXES; ++axis) {
        if ((axis_mask & (1U << axis)) != 0) {
            offset_mm_[axis] = 0.0F;
        }
    }
}

} // namespace vertex::gcode
