#include "vertex/app/MainApp.hpp"

#include "vertex/motion/Motion.hpp"
#include "vertex/thermal/Thermal.hpp"

namespace vertex::app {

std::uint32_t runMain(vertex::hal::IHeater& heater)
{
    return vertex::motion::runMotion(heater, 1U) + vertex::thermal::runThermal(heater, 2U);
}

}  // namespace vertex::app
