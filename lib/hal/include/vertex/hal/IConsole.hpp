#pragma once

#include <cstddef>

namespace vertex::hal
{

// A line-oriented text console: USB serial on the main board. Contract: neither call blocks.
// readLine() copies one complete line without its terminator into `out`, NUL-terminated, and
// returns true; it returns false when no complete line is waiting. A line longer than
// `capacity - 1` characters is never handed over as another command: it is cut only in its
// comment, or discarded whole. writeLine() appends the terminator and may drop
// the text when the sink is full: output never delays the caller. Not for the motion path.
class IConsole
{
  public:
    [[nodiscard]] virtual bool readLine(char* out, size_t capacity) = 0;
    virtual void writeLine(const char* text) = 0;

  protected:
    ~IConsole() = default;
};

} // namespace vertex::hal
