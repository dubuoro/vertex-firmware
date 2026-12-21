// Host test of core::BootGuard: a step that reset the board is left out once (#183).
#include <unity.h>

#include "vertex/core/BootGuard.hpp"

using vertex::core::enterGuarded;
using vertex::core::leaveGuarded;

void setUp() {}
void tearDown() {}

void test_a_step_that_returned_runs_again_at_the_next_boot()
{
    uint32_t mark = 0;
    TEST_ASSERT_TRUE(enterGuarded(mark));
    leaveGuarded(mark);
    TEST_ASSERT_TRUE(enterGuarded(mark));
}

void test_a_step_that_did_not_return_is_left_out_once()
{
    uint32_t mark = 0;
    TEST_ASSERT_TRUE(enterGuarded(mark));
    TEST_ASSERT_FALSE(enterGuarded(mark)); // the reset came from inside
    TEST_ASSERT_TRUE(enterGuarded(mark));  // the boot after tries again
}

void test_what_memory_holds_after_a_power_up_does_not_skip_the_step()
{
    uint32_t mark = 0xFFFF'FFFF;
    TEST_ASSERT_TRUE(enterGuarded(mark));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_step_that_returned_runs_again_at_the_next_boot);
    RUN_TEST(test_a_step_that_did_not_return_is_left_out_once);
    RUN_TEST(test_what_memory_holds_after_a_power_up_does_not_skip_the_step);
    return UNITY_END();
}
