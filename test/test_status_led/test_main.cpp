// The patterns of the toolhead's status LED, which show its state with no console and no probe.
#include <unity.h>

#include "vertex/toolhead/StatusLed.hpp"

using vertex::core::Tick;
using vertex::core::TopState;
using vertex::toolhead::statusLedLit;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint64_t SECOND = 2'000'000;

// How often the LED changes in ten seconds, looked at each millisecond.
int changes(TopState state)
{
    int count = 0;
    bool lit = statusLedLit(state, Tick(0));
    for (uint64_t t = 2'000; t < 10 * SECOND; t += 2'000) {
        const bool now = statusLedLit(state, Tick(t));
        count += now != lit ? 1 : 0;
        lit = now;
    }
    return count;
}

void idle_and_active_are_dark()
{
    TEST_ASSERT_FALSE(statusLedLit(TopState::Idle, Tick(0)));
    TEST_ASSERT_FALSE(statusLedLit(TopState::Active, Tick(0)));
    TEST_ASSERT_EQUAL(0, changes(TopState::Idle));
    TEST_ASSERT_EQUAL(0, changes(TopState::Active));
}

void estop_stays_lit()
{
    TEST_ASSERT_TRUE(statusLedLit(TopState::Estop, Tick(0)));
    TEST_ASSERT_EQUAL(0, changes(TopState::Estop));
}

// About one blink a second, and about eight: far enough apart to tell by eye.
void init_blinks_slowly_and_error_fast()
{
    TEST_ASSERT_INT_WITHIN(2, 19, changes(TopState::Init));
    TEST_ASSERT_INT_WITHIN(5, 152, changes(TopState::Error));
}

// The pattern goes on past the 32 bits of the counter under the tick.
void the_blink_goes_on_past_a_wrap_of_the_counter()
{
    const uint64_t wrap = 1ULL << 32U;
    TEST_ASSERT_TRUE(statusLedLit(TopState::Init, Tick(wrap)));
    TEST_ASSERT_FALSE(statusLedLit(TopState::Init, Tick(wrap + (1U << 20U))));
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(idle_and_active_are_dark);
    RUN_TEST(estop_stays_lit);
    RUN_TEST(init_blinks_slowly_and_error_fast);
    RUN_TEST(the_blink_goes_on_past_a_wrap_of_the_counter);
    return UNITY_END();
}
