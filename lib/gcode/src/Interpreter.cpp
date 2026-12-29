#include "vertex/gcode/Interpreter.hpp"

namespace vertex::gcode
{

core::Status Interpreter::apply(Command& command, const float (&position_mm)[AXES], float e_mm)
{
    Modes& modes = modes_[source_];
    if (command.type == CommandType::SaveState) {
        saved_[source_] = modes;
        has_saved_[source_] = true;
    } else if (command.type == CommandType::RestoreState) {
        if (!has_saved_[source_]) {
            return core::Status::Rejected;
        }
        modes = saved_[source_];
    } else if (command.type == CommandType::Absolute) {
        modes.relative = false;
    } else if (command.type == CommandType::Relative) {
        modes.relative = true;
    } else if (command.type == CommandType::ExtrudeAbsolute) {
        modes.e_relative = false;
    } else if (command.type == CommandType::ExtrudeRelative) {
        modes.e_relative = true;
    } else if (command.type == CommandType::SpeedFactor) {
        factor_ = command.percent / 100.0F;
    } else if (command.type == CommandType::FlowFactor) {
        flow_ = command.percent / 100.0F;
    }
    for (uint8_t axis = 0; axis < AXES; ++axis) {
        if ((command.axis_mask & (1U << axis)) == 0) {
            continue;
        }
        if (command.type == CommandType::SetOffset) {
            offset_mm_[axis] = position_mm[axis] - command.value_mm[axis];
        } else if (command.type == CommandType::Move) {
            command.value_mm[axis] += modes.relative ? position_mm[axis] : offset_mm_[axis];
        }
    }
    if (command.type != CommandType::Move) {
        return core::Status::Ok;
    }
    if (command.has_e) {
        const bool relative = modes.relative || modes.e_relative;
        const float asked = relative ? command.value_e : command.value_e - e_mm;
        command.e_delta_mm = asked * flow_;
        command.e_end_mm = e_mm + asked;
    }
    // A feed that is not positive is refused by the mover, and does not replace the last good one.
    if (command.has_feed && command.feed_mm_min > 0.0F) {
        modes.feed_mm_min = command.feed_mm_min;
    } else if (!command.has_feed && modes.feed_mm_min > 0.0F) {
        command.has_feed = true;
        command.feed_mm_min = modes.feed_mm_min;
    }
    command.feed_mm_min *= factor_;
    return core::Status::Ok;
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
