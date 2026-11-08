#pragma once
#include <cstdint>

namespace vertex::hal {

class IHeater
{
public:
    virtual void setDuty(std::uint16_t permille) = 0;

protected:
    ~IHeater() = default;
};

}  // namespace vertex::hal
