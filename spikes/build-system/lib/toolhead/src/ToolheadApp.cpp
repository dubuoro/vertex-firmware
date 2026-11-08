#include "vertex/toolhead/ToolheadApp.hpp"

#include "vertex/thermal/Thermal.hpp"

namespace vertex::toolhead {

std::uint32_t runToolhead(vertex::hal::IHeater& heater)
{
    return vertex::thermal::runThermal(heater, 41U);
}

}  // namespace vertex::toolhead
