#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::core
{

enum class Line : uint8_t {
    None,
    Ready,
    TooLong,
};

// Assembles the lines of hal::IConsole from received characters. A line ends at CR or LF and an
// empty one is skipped. What does not fit is cut when it is comment,
// which here is a `;` at the start or after a blank: a file name may hold one (gcode §3); a line
// that does not fit otherwise is TooLong and discarded whole, as a cut line is another command. One
// holding a NUL is discarded unsaid.
template <size_t N>
class LineBuffer
{
  public:
    // Takes one character. On Ready the line is in `out`, NUL-terminated.
    [[nodiscard]] Line push(char c, char* out, size_t capacity)
    {
        if (c != '\n' && c != '\r') {
            comment_ = comment_ || (c == ';' && after_blank_);
            after_blank_ = c == ' ' || c == '\t';
            if (c == '\0') {
                nul_ = true;
            } else if (length_ < N && length_ + 1 < capacity) {
                text_[length_++] = c;
            } else if (!comment_ && c != ' ' && c != '\t') {
                too_long_ = true;
            }
            return Line::None;
        }
        Line line = Line::None;
        if (!nul_ && too_long_) {
            line = Line::TooLong;
        } else if (!nul_ && length_ > 0) {
            for (size_t i = 0; i < length_; ++i) {
                out[i] = text_[i];
            }
            out[length_] = '\0';
            line = Line::Ready;
        }
        length_ = 0;
        comment_ = false;
        too_long_ = false;
        nul_ = false;
        after_blank_ = true;
        return line;
    }

  private:
    char text_[N] = {};
    size_t length_ = 0;
    bool comment_ = false;
    bool too_long_ = false;
    bool nul_ = false;
    bool after_blank_ = true; // the start of a line counts
};

} // namespace vertex::core
