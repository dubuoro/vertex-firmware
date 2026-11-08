#include <cstdio>

#include "vertex/app/MainApp.hpp"

namespace {
class FakeHeater final : public vertex::hal::IHeater
{
public:
    void setDuty(std::uint16_t) override {}
};
}  // namespace

int main()
{
    FakeHeater heater;
    std::printf("%u\n", static_cast<unsigned>(vertex::app::runMain(heater)));
    return 0;
}
