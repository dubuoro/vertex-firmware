#pragma once

// The motion context of the main board: it plans the moves and prepares the parts in float, so
// that the step interrupt on the same core only writes pulses (ADR 0002, ADR 0007).
#include "StepOutput.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/motion/Motion.hpp"

namespace vertex::platform
{

// Once: a task on core 1 that calls service() every tick, 1 ms.
[[nodiscard]] core::Status startMotionTask(motion::Motion& motion, StepOutput& steps);

#ifdef VERTEX_BENCH
// The planner hung for good, for the check of the watchdog (#26): the ring runs dry.
void suspendMotionTask();
#endif

} // namespace vertex::platform
