#pragma once

#include <cstdint>

#include "vertex/gcode/Parser.hpp"

namespace vertex::gcode
{

// The modal state of the lines: absolute or relative, the feed, the G92 offset and the speed
// and flow factors. The first two belong to the source of the line; the others are of the machine.
class Interpreter
{
  public:
    static constexpr uint8_t SOURCES = 3; // the two consoles and the file of a job

    // The modes of a source back to those at boot, and nothing saved.
    void reset(uint8_t source)
    {
        modes_[source] = Modes{};
        has_saved_[source] = false;
    }
    // Whose modes the next apply() reads and changes. Below SOURCES.
    void select(uint8_t source) { source_ = source; }
    // Applies a mode change, or turns a Move into machine mm and a feed. `position_mm` is where the
    // line before ends, in machine mm, and `e_mm` the E the file reads there: the interpreter keeps
    // no E position. Other commands pass unchanged. A restore with nothing saved is refused.
    core::Status apply(Command& command, const float (&position_mm)[AXES], float e_mm);
    // Homing or M998 declared the machine position of these axes: their offset is over.
    void clearOffset(uint8_t axis_mask);
    // Machine position minus the position the file reads.
    float offset(uint8_t axis) const { return offset_mm_[axis]; }

    // The factors of M220 and M221.
    float speedFactor() const { return factor_; }
    float flowFactor() const { return flow_; }
    // The modes of a source; G91 does not change what relativeE() tells.
    bool relative(uint8_t source) const { return modes_[source].relative; }
    bool relativeE(uint8_t source) const { return modes_[source].e_relative; }

  private:
    struct Modes
    {
        bool relative = false;
        bool e_relative = false;  // M83; G91 makes E relative too
        float feed_mm_min = 0.0F; // none until a line gives one
    };
    Modes modes_[SOURCES]{};
    Modes saved_[SOURCES]{};
    bool has_saved_[SOURCES]{};
    uint8_t source_ = 0;
    float factor_ = 1.0F;
    float flow_ = 1.0F;
    float offset_mm_[AXES] = {0.0F, 0.0F, 0.0F};
};

} // namespace vertex::gcode
