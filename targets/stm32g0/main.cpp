// The composition root of the toolhead (#75): it makes the platform of each seam, wires
// toolhead::Toolhead by reference and runs its state task, which is all that runs.
#include "platform/CanBus.hpp"
#include "platform/Platform.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/core/assertion.hpp"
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
    // First: the extruder driver off. The heater pin is left as the reset and the bootloader leave
    // it: nothing configures it before phase 7.
    static platform::ExtruderEnable extruder;
    extruder.init();
    VERTEX_ALWAYS_ASSERT(platform::initClocks() == Status::Ok);

    static platform::TickSource clock;
    clock.init();
    static platform::CanBus can;
    VERTEX_ALWAYS_ASSERT(can.init() == Status::Ok);
    static platform::Watchdog watchdog;
    static platform::BoardReset reset;
    static vertex::core::EstopLatch latch;

    static vertex::toolhead::Toolhead tool({clock, can, extruder, watchdog, reset, latch},
                                           {vertex::core::BUILD_ID, WATCHDOG_TIMEOUT});
    VERTEX_ALWAYS_ASSERT(tool.init() == Status::Ok);
    for (;;) {
        tool.poll();
    }
}
