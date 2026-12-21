// Host test of core::Rejoin: when the network is asked for again, and what is said (#190).
#include <unity.h>

#include "vertex/core/Rejoin.hpp"

using namespace vertex::core;

void setUp() {}
void tearDown() {}

namespace
{

Tick at(uint64_t periods, uint32_t extra = 0)
{
    return Tick(periods * Rejoin::PERIOD.count() + extra);
}

} // namespace

void test_nothing_is_due_before_a_failure()
{
    Rejoin rejoin;
    TEST_ASSERT_FALSE(rejoin.due(at(10)));
}

void test_a_failed_first_join_is_said_once_and_tried_again_after_the_period()
{
    Rejoin rejoin;
    TEST_ASSERT_TRUE(rejoin.failed(at(1)) == LinkNotice::JoinFailed);
    TEST_ASSERT_FALSE(rejoin.due(at(1, 1)));
    TEST_ASSERT_TRUE(rejoin.due(at(2, 1)));
    TEST_ASSERT_TRUE(rejoin.failed(at(2, 2)) == LinkNotice::None);
}

void test_a_loss_after_a_join_is_told_from_a_failed_join()
{
    Rejoin rejoin;
    rejoin.joined();
    TEST_ASSERT_TRUE(rejoin.failed(at(1)) == LinkNotice::Lost);
    TEST_ASSERT_TRUE(rejoin.failed(at(1, 5)) == LinkNotice::None);
}

void test_an_attempt_that_brings_no_answer_is_repeated()
{
    Rejoin rejoin;
    (void)rejoin.failed(at(1));
    TEST_ASSERT_TRUE(rejoin.due(at(2, 1)));
    TEST_ASSERT_FALSE(rejoin.due(at(2, 2)));
    TEST_ASSERT_TRUE(rejoin.due(at(3, 2)));
}

void test_a_join_stops_the_attempts()
{
    Rejoin rejoin;
    (void)rejoin.failed(at(1));
    rejoin.joined();
    TEST_ASSERT_FALSE(rejoin.due(at(10)));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_nothing_is_due_before_a_failure);
    RUN_TEST(test_a_failed_first_join_is_said_once_and_tried_again_after_the_period);
    RUN_TEST(test_a_loss_after_a_join_is_told_from_a_failed_join);
    RUN_TEST(test_an_attempt_that_brings_no_answer_is_repeated);
    RUN_TEST(test_a_join_stops_the_attempts);
    return UNITY_END();
}
