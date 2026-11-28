// The parts of the toolhead's platform that hold no register: the 64-bit tick over a 32-bit
// counter and the setting of the independent watchdog.
#include <unity.h>

#include "../../targets/stm32g0/platform/IwdgSetting.hpp"
#include "vertex/core/TickExtender.hpp"

using vertex::core::TickExtender;
using vertex::platform::iwdgSetting;
using vertex::platform::IwdgSetting;

void setUp() {}
void tearDown() {}

namespace
{

void a_count_that_goes_on_is_the_tick()
{
    TickExtender extender;
    TEST_ASSERT_EQUAL_UINT64(5, extender.extend(5).count());
    TEST_ASSERT_EQUAL_UINT64(5, extender.extend(5).count());
    TEST_ASSERT_EQUAL_UINT64(0xFFFF'FFFFULL, extender.extend(0xFFFF'FFFFU).count());
}

void a_count_that_goes_back_has_wrapped()
{
    TickExtender extender;
    (void)extender.extend(0xFFFF'FFF0U);
    TEST_ASSERT_EQUAL_UINT64(0x1'0000'0010ULL, extender.extend(0x10).count());
    (void)extender.extend(0xFFFF'FFFFU);
    TEST_ASSERT_EQUAL_UINT64(0x2'0000'0000ULL, extender.extend(0).count());
}

// The reload counts of the LSI, 32 kHz, divided by 4 << prescaler.
void a_second_takes_the_smallest_prescaler_that_holds_it()
{
    IwdgSetting setting{};
    TEST_ASSERT_TRUE(iwdgSetting(1'000, setting));
    TEST_ASSERT_EQUAL_UINT8(1, setting.prescaler); // divided by 8: 4,000 counts
    TEST_ASSERT_EQUAL_UINT16(3'999, setting.reload);
}

void the_timeout_is_never_shorter_than_asked()
{
    IwdgSetting setting{};
    TEST_ASSERT_TRUE(iwdgSetting(4'097, setting)); // one past the range of the divider by 32
    TEST_ASSERT_EQUAL_UINT8(4, setting.prescaler); // divided by 64: 2,048.5 counts, rounded up
    TEST_ASSERT_EQUAL_UINT16(2'048, setting.reload);
    TEST_ASSERT_TRUE(iwdgSetting(1, setting));
    TEST_ASSERT_EQUAL_UINT8(0, setting.prescaler);
    TEST_ASSERT_EQUAL_UINT16(7, setting.reload);
}

void the_longest_and_what_is_beyond_it()
{
    IwdgSetting setting{};
    TEST_ASSERT_TRUE(iwdgSetting(32'768, setting));
    TEST_ASSERT_EQUAL_UINT8(6, setting.prescaler);
    TEST_ASSERT_EQUAL_UINT16(4'095, setting.reload);
    TEST_ASSERT_FALSE(iwdgSetting(32'769, setting));
    TEST_ASSERT_FALSE(iwdgSetting(0xFFFF'FFFFU, setting));
    TEST_ASSERT_FALSE(iwdgSetting(0, setting));
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(a_count_that_goes_on_is_the_tick);
    RUN_TEST(a_count_that_goes_back_has_wrapped);
    RUN_TEST(a_second_takes_the_smallest_prescaler_that_holds_it);
    RUN_TEST(the_timeout_is_never_shorter_than_asked);
    RUN_TEST(the_longest_and_what_is_beyond_it);
    return UNITY_END();
}
