// The composition root of the toolhead (#75): it makes the platform of each seam, wires
// toolhead::Toolhead by reference and runs its state task, which is all that runs.
#include "platform/CanBus.hpp"
#include "platform/Platform.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/core/assertion.hpp"
#include "vertex/toolhead/StatusLed.hpp"
#include "vertex/toolhead/Toolhead.hpp"

namespace
{

using vertex::core::Status;

// TODO(#26): the timeout is not chosen; this is the second that the phase 0 spikes ran with, in
// ticks.
constexpr vertex::core::Ticks WATCHDOG_TIMEOUT(2'000'000);

} // namespace

// TODO(#95): the admin frame that asks for the bootloader is not read (update §2).
int main()
{
    namespace platform = vertex::platform;

    platform::takeVectorTable();
    // First: the extruder driver off.
    // TODO(#97): the heater gate, PB13, floats while this image runs. Nothing configures it before
    // phase 7, and the heater stays disconnected until then.
    static platform::ExtruderEnable extruder;
    VERTEX_ALWAYS_ASSERT(extruder.init() == Status::Ok);
    static platform::StatusLed led;
    VERTEX_ALWAYS_ASSERT(led.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(platform::initClocks() == Status::Ok);

    static platform::TickSource clock;
    VERTEX_ALWAYS_ASSERT(clock.init() == Status::Ok);
    static vertex::core::EstopLatch latch;
    static platform::CanBus can;
    can.setEstopLatch(latch);
    VERTEX_ALWAYS_ASSERT(can.init() == Status::Ok);
    static platform::Watchdog watchdog;
    static platform::BoardReset reset;

    static vertex::toolhead::Toolhead tool({clock, can, extruder, watchdog, reset, latch},
                                           {vertex::core::BUILD_ID, WATCHDOG_TIMEOUT});
    VERTEX_ALWAYS_ASSERT(tool.init() == Status::Ok);
    for (;;) {
        tool.poll();
        led.set(vertex::toolhead::statusLedLit(tool.state(), clock.now()));
#ifdef VERTEX_BENCH
        // After the LED: a stall ends at the next poll(), which takes a queued ESTOP, and not at a
        // write of the state from before the stall over the LED that the interrupt lit.
        platform::benchPoll();
#endif
    }
}
