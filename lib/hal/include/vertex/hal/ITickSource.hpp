#pragma once

#include "vertex/core/Tick.hpp"

namespace vertex::hal
{

// The free-running clock of the board in ticks of 0.5 us (time §1).
// Contract: never goes backwards; does not block; callable from an interrupt; the cost of a read
// is a few cycles, so a step interrupt may use it. The state task of each board reads it at every
// pass, which a platform that extends a narrow counter relies on.
class ITickSource
{
  public:
    virtual core::Tick now() const = 0;

  protected:
    ~ITickSource() = default;
};

} // namespace vertex::hal
