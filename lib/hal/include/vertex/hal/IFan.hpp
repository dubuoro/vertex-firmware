#pragma once

#include <cstdint>

namespace vertex::hal
{

// The output of a fan. Contract: off from reset; set() takes a duty of 255, does not block beyond a
// few timer clocks, and duty() reports what the output was last told.
class IFan
{
  public:
    virtual void set(uint8_t duty) = 0;
    virtual uint8_t duty() const = 0;

  protected:
    ~IFan() = default;
};

} // namespace vertex::hal
