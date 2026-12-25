// The composition root of the toolhead (#75): it makes the platform of each seam, wires
// toolhead::Toolhead by reference and runs its state task, which is all that runs.
#include "platform/CanBus.hpp"
#include "platform/Platform.hpp"
#include "platform/StepTimer.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/core/assertion.hpp"
#include "vertex/toolhead/StatusLed.hpp"
#include "vertex/toolhead/Toolhead.hpp"

namespace
{

using vertex::core::Status;

// 100 ms, in ticks: the longest pass measured was 54 us, with a limit of 10 ms (#167). Measured
// with no heater, ADC or extruder in the loop, so again in phases 6 and 7.
constexpr vertex::core::Ticks WATCHDOG_TIMEOUT(200'000);

} // namespace

int main()
{
    namespace platform = vertex::platform;

    platform::takeVectorTable();
    // First: the extruder driver and the heater off.
    static platform::Heater heater;
    VERTEX_ALWAYS_ASSERT(heater.init() == Status::Ok);
    static platform::ExtruderEnable extruder;
    VERTEX_ALWAYS_ASSERT(extruder.init() == Status::Ok);
    static platform::StatusLed led;
    VERTEX_ALWAYS_ASSERT(led.init() == Status::Ok);
    VERTEX_ALWAYS_ASSERT(platform::initClocks() == Status::Ok);

    static platform::HeaterSensor sensor;
    VERTEX_ALWAYS_ASSERT(sensor.init() == Status::Ok);
    static platform::Fan part_fan(platform::Fan::Pin::Pa0);
    VERTEX_ALWAYS_ASSERT(part_fan.init() == Status::Ok);
    static platform::Fan hotend_fan(platform::Fan::Pin::Pa1);
    VERTEX_ALWAYS_ASSERT(hotend_fan.init() == Status::Ok);
    static platform::TickSource clock;
    VERTEX_ALWAYS_ASSERT(clock.init() == Status::Ok);
    static platform::StepTimer step_timer;
    VERTEX_ALWAYS_ASSERT(step_timer.init() == Status::Ok);
    static platform::DriverBus driver_bus;
    VERTEX_ALWAYS_ASSERT(driver_bus.init() == Status::Ok);
    static vertex::core::EstopLatch latch;
    static platform::CanBus can;
    can.setEstopLatch(latch);
#ifdef VERTEX_BENCH
    can.setDriverBus(driver_bus);
    can.setSensor(sensor);
#endif
    static platform::Watchdog watchdog;
    static platform::BoardReset reset;
    static platform::Bootloader bootloader;

    static vertex::toolhead::Toolhead tool({clock, can, extruder, watchdog, reset, bootloader,
                                            latch, step_timer, driver_bus, sensor, heater, part_fan,
                                            hotend_fan},
                                           {vertex::core::BUILD_ID, WATCHDOG_TIMEOUT});
    VERTEX_ALWAYS_ASSERT(tool.init() == Status::Ok);
#ifdef VERTEX_BENCH
    can.setQueueStats(tool.queueStats());
#endif
    // Last: the main board sends what queued up while this board was away in one burst, and the
    // start of the watchdog above is long enough for it to overflow the receive ring (#221).
    VERTEX_ALWAYS_ASSERT(can.init() == Status::Ok);
    for (;;) {
        tool.poll();
        led.set(vertex::toolhead::statusLedLit(tool.state(), clock.now()));
#ifdef VERTEX_BENCH
        // After the LED: a stall ends at the next poll(), which takes a queued ESTOP, and not at a
        // write of the state from before the stall over the LED that the interrupt lit.
        platform::benchPoll();
        if (uint32_t celsius = 0; platform::takeBenchHeat(celsius)) {
            tool.setHeaterTarget(static_cast<float>(celsius));
        }
#endif
    }
}
