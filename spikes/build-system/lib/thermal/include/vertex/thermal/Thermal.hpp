#pragma once
#include <cstdint>

#include "vertex/hal/IHeater.hpp"

namespace vertex::thermal {

[[nodiscard]] std::uint32_t runThermal(vertex::hal::IHeater& heater, std::uint32_t ticks);

}  // namespace vertex::thermal
