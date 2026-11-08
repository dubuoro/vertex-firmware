#include "vertex/toolhead/ToolheadApp.hpp"

namespace {
class NullHeater final : public vertex::hal::IHeater
{
public:
    void setDuty(std::uint16_t) override {}
};
}  // namespace

int main()
{
    NullHeater heater;
    (void)vertex::toolhead::runToolhead(heater);
    for (;;) {
    }
}
