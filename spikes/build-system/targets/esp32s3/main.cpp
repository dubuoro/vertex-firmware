#include "vertex/app/MainApp.hpp"

namespace {
class NullHeater final : public vertex::hal::IHeater
{
public:
    void setDuty(std::uint16_t) override {}
};
}  // namespace

extern "C" void app_main()
{
    NullHeater heater;
    (void)vertex::app::runMain(heater);
}
