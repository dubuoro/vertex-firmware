#pragma once

#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::gcode
{

enum class CommandType : uint8_t {
    None,          // a blank line or a comment
    Move,          // G0 or G1: a straight move of the axes named by axis_mask
    EmergencyStop, // M112
    ToolheadReset, // M999: restart a toolhead that is latched in ESTOP
    Pause,         // M25: brake the move under way and hold the rest
    Resume,        // M24: play what is held
    SetPosition,   // M998: the axes named by axis_mask are at these positions
    Home,          // G28: home the axes named by axis_mask, all of them when none is named
};

constexpr uint8_t AXES = 3;

struct Command
{
    CommandType type = CommandType::None;
    uint8_t axis_mask = 0; // bit 0 X, bit 1 Y, bit 2 Z
    float value_mm[AXES] = {0.0F, 0.0F, 0.0F};
    bool has_feed = false;
    float feed_mm_min = 0.0F;
};

// The subset so far: `G0`/`G1` with X, Y, Z and F, `M24`, `M25`, `M112`, `G28`, `M998` and `M999`.
// `M998` takes at least one of X, Y and Z, `G28` takes any number of them with no value. Letters
// may be either case and `;` starts a comment. A number is a sign, digits and an optional fraction:
// no exponent. Returns ParseError for a malformed line and Unsupported for a well formed word
// outside the subset. The full parser is the work of phase 3.
[[nodiscard]] core::Status parseLine(const char* line, Command& out);

} // namespace vertex::gcode
