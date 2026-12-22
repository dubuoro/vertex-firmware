// The update of the toolhead from the main board (#212): the sequence of update section 3 against
// a bootloader faked on the virtual bus, with its interruptions and faults.
#include <cstdint>
#include <cstring>
#include <unity.h>

#include "../../targets/host/platform/AssertFailed.hpp"
#include "../../targets/host/platform/Fakes.hpp"
#include "FakeKatapult.hpp"
#include "vertex/app/ToolheadUpdate.hpp"

using namespace vertex;
using app::UpdateError;
using app::UpdateStep;
using test::FakeKatapult;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint32_t IMAGE_BYTES = 9001; // not a whole number of blocks

const uint8_t* image()
{
    static uint8_t bytes[IMAGE_BYTES];
    for (uint32_t i = 0; i < IMAGE_BYTES; ++i) {
        bytes[i] = static_cast<uint8_t>(i * 7U + 3U);
    }
    return bytes;
}

struct Rig
{
    host::FakeTickSource clock;
    host::VirtualCanBus bus;
    FakeKatapult boot{bus.b()};
    app::ToolheadUpdate update{bus.a(), clock};

    void start() { update.start({image(), IMAGE_BYTES}); }
    void pass()
    {
        clock.advance(core::Ticks(2'000)); // 1 ms
        hal::CanFrame frame;
        while (bus.a().receive(frame)) {
            update.receive(frame);
        }
        update.poll();
        boot.poll();
    }
    // Until the update ends; false if it never does.
    bool finish()
    {
        for (uint32_t i = 0; i < 100'000 && update.active(); ++i) {
            pass();
        }
        return !update.active();
    }
    bool run()
    {
        start();
        return finish() && update.step() == UpdateStep::Done;
    }
};

void expectImage(Rig& rig)
{
    TEST_ASSERT_EQUAL_HEX8_ARRAY(image(), rig.boot.at(FakeKatapult::APPLICATION), IMAGE_BYTES);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(image(), rig.boot.at(FakeKatapult::LAUNCH), 8);
    TEST_ASSERT_EQUAL_HEX8(0xFF, rig.boot.at(FakeKatapult::LAUNCH)[8]);
    TEST_ASSERT_TRUE(rig.boot.completed);
    TEST_ASSERT_FALSE(rig.boot.in_bootloader);
}

void test_a_running_toolhead_is_updated()
{
    static Rig rig;
    TEST_ASSERT_TRUE(rig.run());
    expectImage(rig);
    TEST_ASSERT_EQUAL(UpdateError::None, rig.update.error());
}

void test_the_stub_is_erased_first_and_written_last()
{
    static Rig rig;
    TEST_ASSERT_TRUE(rig.run());
    TEST_ASSERT_EQUAL_HEX32(FakeKatapult::LAUNCH, rig.boot.first_write);
    TEST_ASSERT_EQUAL_HEX32(FakeKatapult::LAUNCH, rig.boot.last_write);
}

void test_a_toolhead_left_in_the_bootloader_is_updated()
{
    static Rig rig;
    rig.boot.in_bootloader = true;
    TEST_ASSERT_TRUE(rig.run());
    expectImage(rig);
}

// What a restart of the main board inside a command leaves: nothing the host sends removes it.
void test_a_bootloader_left_deaf_is_reported_and_updated_after_a_power_cycle()
{
    static Rig rig;
    rig.boot.in_bootloader = true;
    rig.boot.leaveHalfCommand();
    TEST_ASSERT_FALSE(rig.run());
    TEST_ASSERT_EQUAL(UpdateError::NoReply, rig.update.error());
    rig.boot.powerCycle();
    TEST_ASSERT_TRUE(rig.run());
    expectImage(rig);
}

// A bus that takes no frame for a while, as a loose cable: the command that was half out is
// finished, never started again.
void test_a_command_half_sent_is_finished_and_not_restarted()
{
    static Rig rig;
    rig.start();
    for (uint32_t i = 0; i < 100'000 && rig.boot.writes < 10; ++i) {
        rig.pass();
    }
    for (uint32_t i = 0; i < 2'000; ++i) { // 2 s with nothing drained from the bus
        rig.clock.advance(core::Ticks(2'000));
        rig.update.poll();
    }
    TEST_ASSERT_TRUE(rig.finish());
    TEST_ASSERT_EQUAL(UpdateStep::Done, rig.update.step());
    expectImage(rig);
}

// A silent toolhead after `n` commands, then power cycled and updated again.
void interruptedAfter(uint32_t n)
{
    static Rig* rig = nullptr;
    static unsigned char storage[sizeof(Rig)];
    rig = new (storage) Rig();
    rig->boot.dies_after = n;
    TEST_ASSERT_FALSE(rig->run());
    TEST_ASSERT_EQUAL(UpdateError::NoReply, rig->update.error());
    rig->boot.powerCycle();
    TEST_ASSERT_TRUE(rig->run());
    expectImage(*rig);
    rig->~Rig();
}

void test_an_update_interrupted_at_any_step_can_be_repeated()
{
    // CONNECT, the erase, the first and a middle block, EOF, the first read, the stub and its read.
    // A silence at COMPLETE, the last one, counts as done.
    const uint32_t blocks = (IMAGE_BYTES + 63) / 64;
    for (const uint32_t n :
         {1U, 2U, 3U, blocks / 2, blocks + 2, blocks + 3, 2 * blocks + 3, 2 * blocks + 4}) {
        interruptedAfter(n);
    }
}

void test_an_interrupted_update_leaves_no_application()
{
    static Rig rig;
    rig.boot.dies_after = 20;
    TEST_ASSERT_FALSE(rig.run());
    TEST_ASSERT_FALSE(rig.boot.applicationValid());
}

void test_a_lost_reply_is_asked_again()
{
    static Rig rig;
    rig.boot.drop_replies = 1;
    TEST_ASSERT_TRUE(rig.run());
    expectImage(rig);
}

// The bootloader jumps to the application after it, so the reply is not asked for again; the stub
// was already read back, and the handshake after the reset tells whether the toolhead started.
void test_a_lost_reply_to_complete_does_not_fail_the_update()
{
    static Rig rig;
    rig.boot.mute_on = test::kat::CMD_COMPLETE;
    TEST_ASSERT_TRUE(rig.run());
    expectImage(rig);
}

void test_a_nack_is_sent_again()
{
    static Rig rig;
    rig.boot.nacks = 2;
    TEST_ASSERT_TRUE(rig.run());
    expectImage(rig);
}

void test_a_command_error_stops_the_update()
{
    static Rig rig;
    rig.boot.error_on = test::kat::CMD_EOF;
    TEST_ASSERT_FALSE(rig.run());
    TEST_ASSERT_EQUAL(UpdateStep::Failed, rig.update.step());
    TEST_ASSERT_EQUAL(UpdateError::Refused, rig.update.error());
    TEST_ASSERT_FALSE(rig.boot.applicationValid());
}

void test_a_block_that_reads_back_different_leaves_the_stub_erased()
{
    static Rig rig;
    rig.boot.corrupt_read = true;
    TEST_ASSERT_FALSE(rig.run());
    TEST_ASSERT_EQUAL(UpdateError::Verify, rig.update.error());
    TEST_ASSERT_FALSE(rig.boot.applicationValid());
    TEST_ASSERT_FALSE(rig.boot.completed);
}

void test_a_toolhead_that_does_not_answer_is_given_up()
{
    static Rig rig;
    rig.boot.present = false;
    TEST_ASSERT_FALSE(rig.run());
    TEST_ASSERT_EQUAL(UpdateError::NoBootloader, rig.update.error());
}

void test_a_bootloader_with_another_layout_is_not_written()
{
    static Rig rig;
    rig.boot.launch = 0x08008000;
    TEST_ASSERT_FALSE(rig.run());
    TEST_ASSERT_EQUAL(UpdateError::Layout, rig.update.error());
    TEST_ASSERT_EQUAL(0, rig.boot.writes);
}

void test_a_stop_ends_after_the_command_under_way()
{
    static Rig rig;
    rig.start();
    for (uint32_t i = 0; i < 100'000 && rig.boot.writes < 10; ++i) {
        rig.pass();
    }
    rig.update.stop();
    TEST_ASSERT_TRUE(rig.finish());
    rig.boot.poll();
    TEST_ASSERT_EQUAL(UpdateError::Stopped, rig.update.error());
    TEST_ASSERT_EQUAL(0, rig.boot.pending());
    TEST_ASSERT_FALSE(rig.boot.completed);
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_running_toolhead_is_updated);
    RUN_TEST(test_the_stub_is_erased_first_and_written_last);
    RUN_TEST(test_a_toolhead_left_in_the_bootloader_is_updated);
    RUN_TEST(test_a_bootloader_left_deaf_is_reported_and_updated_after_a_power_cycle);
    RUN_TEST(test_a_command_half_sent_is_finished_and_not_restarted);
    RUN_TEST(test_an_update_interrupted_at_any_step_can_be_repeated);
    RUN_TEST(test_an_interrupted_update_leaves_no_application);
    RUN_TEST(test_a_lost_reply_is_asked_again);
    RUN_TEST(test_a_lost_reply_to_complete_does_not_fail_the_update);
    RUN_TEST(test_a_nack_is_sent_again);
    RUN_TEST(test_a_command_error_stops_the_update);
    RUN_TEST(test_a_block_that_reads_back_different_leaves_the_stub_erased);
    RUN_TEST(test_a_toolhead_that_does_not_answer_is_given_up);
    RUN_TEST(test_a_bootloader_with_another_layout_is_not_written);
    RUN_TEST(test_a_stop_ends_after_the_command_under_way);
    return UNITY_END();
}
