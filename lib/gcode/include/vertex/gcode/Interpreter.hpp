#pragma once

#include <cstdint>

#include "vertex/gcode/Parser.hpp"

namespace vertex::gcode
{

// The modal state of the lines: absolute or relative, the feed, the G92 offset and the speed
// factor.
class Interpreter
{
  public:
    // Applies a mode change, or turns a Move into machine mm and a feed. `position_mm` is where the
    // line before ends, in machine mm. Other commands pass unchanged.
    void apply(Command& command, const float (&position_mm)[AXES]);
    // Homing or M998 declared the machine position of these axes: their offset is over.
    void clearOffset(uint8_t axis_mask);
    // Machine position minus the position the file reads.
    float offset(uint8_t axis) const { return offset_mm_[axis]; }

  private:
    bool relative_ = false;
    float feed_mm_min_ = 0.0F; // none until a line gives one
    float factor_ = 1.0F;
    float offset_mm_[AXES] = {0.0F, 0.0F, 0.0F};
};

} // namespace vertex::gcode
