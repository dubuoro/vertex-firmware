// Host test of the link messages (link §1, ADR 0006): identifiers, encoding and classification.
#include <unity.h>

#include "vertex/proto/Messages.hpp"

using namespace vertex;
using proto::MessageId;
using proto::MessageType;

void setUp() {}
void tearDown() {}

void test_ids_are_in_priority_order()
{
    // A lower identifier wins arbitration: the stop outranks everything, then the reset, then SYNC.
    TEST_ASSERT_TRUE(MessageId::Estop < MessageId::Reset);
    TEST_ASSERT_TRUE(MessageId::Reset < MessageId::Sync);
    TEST_ASSERT_TRUE(MessageId::Sync < MessageId::HelloMain);
    TEST_ASSERT_TRUE(static_cast<uint16_t>(MessageId::HelloToolhead) <= 0x7FF);
}

void test_every_message_classifies_as_itself()
{
    TEST_ASSERT_EQUAL(MessageType::Estop,
                      proto::classify(proto::makeEstop(core::EstopReason::Console)));
    TEST_ASSERT_EQUAL(MessageType::Reset, proto::classify(proto::makeReset()));
    TEST_ASSERT_EQUAL(MessageType::Sync, proto::classify(proto::makeSync(core::Tick(1))));
    TEST_ASSERT_EQUAL(MessageType::HelloMain,
                      proto::classify(proto::makeHello(MessageId::HelloMain, 7)));
    TEST_ASSERT_EQUAL(MessageType::HelloToolhead,
                      proto::classify(proto::makeHello(MessageId::HelloToolhead, 7)));
}

// The receive interrupts of both boards trip the latch on this alone (state §4, #87).
void test_the_interrupt_predicate_accepts_only_a_whole_estop()
{
    hal::CanFrame f = proto::makeEstop(core::EstopReason::Console);
    TEST_ASSERT_TRUE(proto::isEstop(f));
    f.dlc = 0;
    TEST_ASSERT_FALSE(proto::isEstop(f));
    f = proto::makeEstop(core::EstopReason::Console);
    f.id = static_cast<uint32_t>(MessageId::Reset);
    TEST_ASSERT_FALSE(proto::isEstop(f));
    TEST_ASSERT_FALSE(proto::isEstop(proto::makeHello(MessageId::HelloMain, 1)));
}

void test_a_frame_of_the_wrong_length_is_unknown()
{
    hal::CanFrame f = proto::makeEstop(core::EstopReason::Console);
    f.dlc = 2;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
    f = proto::makeHello(MessageId::HelloMain, 1);
    f.dlc = 3;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
    f = proto::makeReset();
    f.dlc = 1;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
}

void test_an_unrelated_identifier_is_unknown()
{
    hal::CanFrame f;
    f.id = 0x123;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
}

void test_hello_carries_the_version_little_endian()
{
    const hal::CanFrame f = proto::makeHello(MessageId::HelloMain, 0x0102'0304U);
    TEST_ASSERT_EQUAL_UINT8(0x04, f.data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x01, f.data[3]);
    TEST_ASSERT_EQUAL_UINT32(0x0102'0304U, proto::helloVersion(f));
}

void test_sync_carries_the_low_32_bits_of_the_time()
{
    const hal::CanFrame f = proto::makeSync(core::Tick(0x1'0000'0005ULL));
    TEST_ASSERT_EQUAL_UINT32(5, proto::helloVersion(f)); // same 4-byte little-endian layout
}

void test_estop_carries_its_reason()
{
    const hal::CanFrame f = proto::makeEstop(core::EstopReason::Watchdog);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::EstopReason::Watchdog), f.data[0]);
}

void test_the_latch_keeps_the_first_reason_and_never_clears()
{
    core::EstopLatch latch;
    TEST_ASSERT_FALSE(latch.tripped());
    latch.trip(core::EstopReason::Console);
    latch.trip(core::EstopReason::Watchdog);
    TEST_ASSERT_TRUE(latch.tripped());
    TEST_ASSERT_EQUAL(core::EstopReason::Console, latch.reason());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_ids_are_in_priority_order);
    RUN_TEST(test_every_message_classifies_as_itself);
    RUN_TEST(test_the_interrupt_predicate_accepts_only_a_whole_estop);
    RUN_TEST(test_a_frame_of_the_wrong_length_is_unknown);
    RUN_TEST(test_an_unrelated_identifier_is_unknown);
    RUN_TEST(test_hello_carries_the_version_little_endian);
    RUN_TEST(test_sync_carries_the_low_32_bits_of_the_time);
    RUN_TEST(test_estop_carries_its_reason);
    RUN_TEST(test_the_latch_keeps_the_first_reason_and_never_clears);
    return UNITY_END();
}
