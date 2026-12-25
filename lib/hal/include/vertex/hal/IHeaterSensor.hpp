#pragma once

#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

// The thermistor of a heater. Contract: read() takes one conversion, 12 bits, and does not block
// beyond it; a failed read reports it and leaves `count` alone.
class IHeaterSensor
{
  public:
    [[nodiscard]] virtual core::Status read(uint16_t& count) = 0;

  protected:
    ~IHeaterSensor() = default;
};

} // namespace vertex::hal
