#pragma once

#include <cstdint>

#include "vertex/core/Tick.hpp"

namespace vertex::core
{

// The 64-bit tick of a free-running 32-bit counter (time §2). A count below the one before is a
// wrap, so it has to be read at least once in each period of the counter, 35.8 minutes at 2 MHz.
// Not thread safe: a caller that an interrupt may preempt masks it.
class TickExtender
{
  public:
    Tick extend(uint32_t count)
    {
        if (count < last_) {
            ++wraps_;
        }
        last_ = count;
        return Tick((static_cast<uint64_t>(wraps_) << 32U) | count);
    }

  private:
    uint32_t last_ = 0;
    uint32_t wraps_ = 0;
};

} // namespace vertex::core
