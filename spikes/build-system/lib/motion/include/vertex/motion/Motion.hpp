#pragma once
#include <cstdint>

#include "vertex/hal/IHeater.hpp"

namespace vertex::motion {

[[nodiscard]] std::uint32_t runMotion(vertex::hal::IHeater& heater, std::uint32_t ticks);

}  // namespace vertex::motion
