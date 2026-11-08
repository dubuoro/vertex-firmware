#pragma once
#include <cstdint>

#include "vertex/hal/IHeater.hpp"

namespace vertex::toolhead {

[[nodiscard]] std::uint32_t runToolhead(vertex::hal::IHeater& heater);

}  // namespace vertex::toolhead
