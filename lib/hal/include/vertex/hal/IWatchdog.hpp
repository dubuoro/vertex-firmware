#pragma once

#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"

namespace vertex::hal
{

// Contract: once started a watchdog cannot be stopped or its timeout changed. start() returns
// Status::AlreadyStarted the second time. If feed() is not called within the timeout the board
// resets. feed() does not block and is cheap. A zero timeout is a programmer error and asserts.
// The timeout value is the caller's: 5 s on the main board; the toolhead's is not decided (#26).
class IWatchdog
{
  public:
    [[nodiscard]] virtual core::Status start(core::Ticks timeout) = 0;
    virtual void feed() = 0;

  protected:
    ~IWatchdog() = default;
};

} // namespace vertex::hal
