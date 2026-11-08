#include <unity.h>

#include "vertex/app/MainApp.hpp"

namespace {
class FakeHeater final : public vertex::hal::IHeater
{
public:
    void setDuty(std::uint16_t) override {}
};
}  // namespace

void setUp() {}
void tearDown() {}

void test_layers_compose()
{
    FakeHeater heater;
    // runMotion(1) -> 2, runThermal(2) -> 3
    TEST_ASSERT_EQUAL_UINT32(5U, vertex::app::runMain(heater));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_layers_compose);
    return UNITY_END();
}
