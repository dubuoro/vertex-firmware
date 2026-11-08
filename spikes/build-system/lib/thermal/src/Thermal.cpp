#include "vertex/thermal/Thermal.hpp"

#include "vertex/core/ticks.hpp"

namespace vertex::thermal {

std::uint32_t runThermal(vertex::hal::IHeater& heater, std::uint32_t ticks)
{
    heater.setDuty(0);
    return vertex::core::addTicks(ticks, 1U);
}

}  // namespace vertex::thermal
