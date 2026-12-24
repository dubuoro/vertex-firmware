#pragma once

#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::motion
{

// Where the steps of the extruder leave `motion` (extrusion §5). Called from the motion context.
class IExtrusionSink
{
  public:
    // Step times of E in ticks of the stream, rising, all in the direction `dir` (1 or -1).
    // Rejected, and nothing taken, when there is no room. Never blocks.
    [[nodiscard]] virtual core::Status push(const uint64_t* ticks, uint32_t count, int8_t dir) = 0;
    // The run is over: a pause, a restart or nothing left to play.
    virtual void endRun() = 0;
    // The stream restarted: what was taken is not to be played. Never waits.
    virtual void abort() = 0;

  protected:
    ~IExtrusionSink() = default;
};

} // namespace vertex::motion
