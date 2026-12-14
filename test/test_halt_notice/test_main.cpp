// Host test of the notice of a halted main board (#114, link §4): when the ESTOP of a failed
// assertion is due from outside the state task.
#include <unity.h>

#include "vertex/core/HaltNotice.hpp"

using vertex::core::EstopReason;
using vertex::core::HaltNotice;

void setUp() {}
void tearDown() {}

namespace
{

void test_no_notice_while_the_state_task_passes()
{
    HaltNotice notice;
    TEST_ASSERT_FALSE(notice.due(EstopReason::Assert, 20));
    TEST_ASSERT_FALSE(notice.due(EstopReason::Assert, 40));
}

void test_a_stalled_state_task_after_an_assertion_is_due_until_sent()
{
    HaltNotice notice;
    TEST_ASSERT_FALSE(notice.due(EstopReason::Assert, 20));
    TEST_ASSERT_TRUE(notice.due(EstopReason::Assert, 20));
    TEST_ASSERT_TRUE(notice.due(EstopReason::Assert, 20));
}

void test_an_assertion_before_the_first_pass_is_due()
{
    HaltNotice notice;
    TEST_ASSERT_TRUE(notice.due(EstopReason::Assert, 0));
}

void test_a_stalled_state_task_alone_is_not_due()
{
    HaltNotice notice;
    TEST_ASSERT_FALSE(notice.due(EstopReason::None, 0));
    TEST_ASSERT_FALSE(notice.due(EstopReason::Console, 0));
    TEST_ASSERT_FALSE(notice.due(EstopReason::StepStream, 0));
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_no_notice_while_the_state_task_passes);
    RUN_TEST(test_a_stalled_state_task_after_an_assertion_is_due_until_sent);
    RUN_TEST(test_an_assertion_before_the_first_pass_is_due);
    RUN_TEST(test_a_stalled_state_task_alone_is_not_due);
    return UNITY_END();
}
