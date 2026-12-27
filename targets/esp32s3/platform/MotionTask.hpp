#pragma once

// The motion context of the main board: it plans the moves and prepares the parts in float, so
// that the step interrupt on the same core only writes pulses (ADR 0002, ADR 0007).
#include <atomic>
#include <cstdint>

#include "StepOutput.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/motion/Motion.hpp"

namespace vertex::platform
{

// Once, at boot: the motion queues in PSRAM, which only the motion task touches (#302). Asserts
// without it.
[[nodiscard]] motion::Motion::Store& motionStore();

// Once: a task on core 1 that calls service() every tick, 1 ms. It also watches `state_passes`, the
// passes of the state task: with the output running and no pass for 100 ms it cuts the outputs
// (#26).
[[nodiscard]] core::Status startMotionTask(motion::Motion& motion, StepOutput& steps,
                                           const hal::ITickSource& clock,
                                           const std::atomic<uint32_t>& state_passes);

#ifdef VERTEX_BENCH
// The planner hung for good, for the check of the watchdog (#26): the ring runs dry.
void suspendMotionTask();

// The longest time between two passes of the planner, and between two passes of the state task as
// the planner sees them, in us, since the last clear: what the two limits are chosen against.
struct BeatGaps
{
    uint32_t service_us;
    uint32_t state_us;
};
BeatGaps beatGaps(bool clear);
#endif

} // namespace vertex::platform
