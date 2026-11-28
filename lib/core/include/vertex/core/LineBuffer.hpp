#pragma once

#include <cstddef>

namespace vertex::core
{

// Assembles the lines of hal::IConsole from received characters. A line ends at CR or LF and an
// empty one is skipped. A line that does not fit is discarded whole, as is one holding a NUL: a
// cut line is another command.
template <size_t N>
class LineBuffer
{
  public:
    // Takes one character; true when it completes a line, copied NUL-terminated into `out`.
    [[nodiscard]] bool push(char c, char* out, size_t capacity)
    {
        if (c != '\n' && c != '\r') {
            if (c == '\0' || length_ == N) {
                discard_ = true;
            } else {
                text_[length_++] = c;
            }
            return false;
        }
        const bool complete = !discard_ && length_ > 0 && length_ < capacity;
        if (complete) {
            for (size_t i = 0; i < length_; ++i) {
                out[i] = text_[i];
            }
            out[length_] = '\0';
        }
        length_ = 0;
        discard_ = false;
        return complete;
    }

  private:
    char text_[N] = {};
    size_t length_ = 0;
    bool discard_ = false;
};

} // namespace vertex::core
