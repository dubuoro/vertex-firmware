#pragma once

// Tells the toolhead of a failed assertion that left the state task halted (link §4, #114).
#include <atomic>
#include <cstdint>

#include "CanBus.hpp"
#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/Status.hpp"

namespace vertex::platform
{

// Makes the task, once, on core 1: the state task and the CAN node are on core 0, where the
// assertion that halts them may be. `passes` counts the passes of the state task. After can.init().
[[nodiscard]] core::Status startHaltNotifier(CanBus& can, const core::EstopLatch& latch,
                                             const std::atomic<uint32_t>& passes);

} // namespace vertex::platform
