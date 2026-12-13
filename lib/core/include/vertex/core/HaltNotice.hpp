#pragma once

#include <cstdint>

#include "vertex/core/EstopLatch.hpp"

namespace vertex::core
{

// When the ESTOP of a failed assertion is due from outside the state task (link §4, #114): the
// assertion has tripped the latch and the state task has stopped passing. While it passes it sends
// the frame itself, and a second sender beside it trips an assertion in the CAN driver (#17).
class HaltNotice
{
  public:
    // Asked at a period far longer than a pass, with the count of passes of the state task.
    bool due(EstopReason reason, uint32_t passes)
    {
        const bool stalled = passes == seen_;
        seen_ = passes;
        return stalled && reason == EstopReason::Assert;
    }

  private:
    uint32_t seen_ = 0;
};

} // namespace vertex::core
