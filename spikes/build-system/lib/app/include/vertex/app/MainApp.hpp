#pragma once
#include <cstdint>

#include "vertex/hal/IHeater.hpp"

namespace vertex::app {

[[nodiscard]] std::uint32_t runMain(vertex::hal::IHeater& heater);

}  // namespace vertex::app
