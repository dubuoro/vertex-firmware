#include "vertex/motion/Motion.hpp"

#include "vertex/core/ticks.hpp"

namespace vertex::motion {

std::uint32_t runMotion(vertex::hal::IHeater& heater, std::uint32_t ticks)
{
    heater.setDuty(0);
    return vertex::core::addTicks(ticks, 1U);
}

}  // namespace vertex::motion
