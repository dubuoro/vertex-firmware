// Host test of the link messages (link §1, ADR 0006): identifiers, encoding and classification.
#include <unity.h>

#include "vertex/proto/Bench.hpp"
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
    TEST_ASSERT_TRUE(MessageId::MainBoot < MessageId::HelloMain); // told before it is asked
    TEST_ASSERT_TRUE(static_cast<uint16_t>(MessageId::HelloToolhead) <= 0x7FF);
}

void test_every_message_classifies_as_itself()
{
    TEST_ASSERT_EQUAL(MessageType::Estop,
                      proto::classify(proto::makeEstop(core::EstopReason::Console)));
    TEST_ASSERT_EQUAL(MessageType::Reset, proto::classify(proto::makeReset()));
    TEST_ASSERT_EQUAL(MessageType::MainBoot, proto::classify(proto::makeMainBoot()));
    TEST_ASSERT_EQUAL(MessageType::Sync, proto::classify(proto::makeSync(core::Tick(1))));
    TEST_ASSERT_EQUAL(MessageType::HelloMain,
                      proto::classify(proto::makeHello(MessageId::HelloMain, 7)));
    TEST_ASSERT_EQUAL(MessageType::HelloToolhead,
                      proto::classify(proto::makeHelloToolhead(7, core::TopState::Idle)));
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
    f = proto::makeMainBoot();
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

void test_the_toolhead_hello_carries_its_state_after_the_version()
{
    const hal::CanFrame f = proto::makeHelloToolhead(0x0102'0304U, core::TopState::Estop);
    TEST_ASSERT_EQUAL_UINT8(5, f.dlc);
    TEST_ASSERT_EQUAL_UINT32(0x0102'0304U, proto::helloVersion(f));
    TEST_ASSERT_EQUAL(core::TopState::Estop, proto::helloState(f));
    TEST_ASSERT_EQUAL(MessageType::HelloToolhead, proto::classify(f));
}

void test_a_toolhead_hello_without_a_state_or_with_an_unknown_one_is_ignored()
{
    hal::CanFrame f = proto::makeHelloToolhead(1, core::TopState::Idle);
    f.dlc = 4; // the form before the state was added
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
    f = proto::makeHelloToolhead(1, core::TopState::Idle);
    f.data[4] = static_cast<uint8_t>(core::TopState::Estop) + 1U;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
    // The hello of the main board stays four bytes.
    TEST_ASSERT_EQUAL(MessageType::HelloMain,
                      proto::classify(proto::makeHello(MessageId::HelloMain, 1)));
}

void test_the_dropped_frames_of_the_toolhead_are_carried_as_a_count()
{
    hal::CanFrame f = proto::makeToolheadDropped(0x0102'0304U);
    TEST_ASSERT_EQUAL_UINT8(4, f.dlc);
    TEST_ASSERT_EQUAL(MessageType::ToolheadDropped, proto::classify(f));
    TEST_ASSERT_EQUAL_UINT32(0x0102'0304U, proto::droppedCount(f));
    f.dlc = 3;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
}

void test_sync_carries_the_low_32_bits_of_the_time()
{
    const hal::CanFrame f = proto::makeSync(core::Tick(0x1'0000'0005ULL));
    TEST_ASSERT_EQUAL_UINT32(5, proto::helloVersion(f)); // same 4-byte little-endian layout
}

void test_sync_and_follow_up_carry_a_number()
{
    const hal::CanFrame sync = proto::makeSync(core::Tick(9), 200);
    TEST_ASSERT_EQUAL_UINT8(5, sync.dlc);
    TEST_ASSERT_EQUAL_UINT8(200, proto::syncSeq(sync));
    const hal::CanFrame f = proto::makeFollowUp(0x0102'0304U, 200);
    TEST_ASSERT_EQUAL(MessageType::FollowUp, proto::classify(f));
    TEST_ASSERT_EQUAL_UINT32(0x0102'0304U, proto::followUpTick(f));
    TEST_ASSERT_EQUAL_UINT8(200, proto::followUpSeq(f));
    TEST_ASSERT_TRUE(MessageId::Sync < MessageId::FollowUp);
    TEST_ASSERT_TRUE(MessageId::FollowUp < MessageId::HelloMain);
    hal::CanFrame short_one = f;
    short_one.dlc = 4;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(short_one));
    short_one = sync;
    short_one.dlc = 4;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(short_one));
}

void test_the_toolhead_hello_says_whether_it_is_synced()
{
    hal::CanFrame f = proto::makeHelloToolhead(1, core::TopState::Estop, true);
    TEST_ASSERT_EQUAL(MessageType::HelloToolhead, proto::classify(f));
    TEST_ASSERT_EQUAL(core::TopState::Estop, proto::helloState(f));
    TEST_ASSERT_TRUE(proto::helloSynced(f));
    TEST_ASSERT_FALSE(proto::helloSynced(proto::makeHelloToolhead(1, core::TopState::Idle)));
    f.data[4] = 0x7F;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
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

// The bench commands (#106): a typo is a failed test and not a wasted bench run.
void test_every_bench_command_parses()
{
    proto::BenchLine b;
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!assert task", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::AssertTask, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!assert isr", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::AssertIsr, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!erase gate", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::EraseGate, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!erase wrapped", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::EraseWrapped, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!erase raw", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::EraseRaw, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th assert", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThAssert, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!fill", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Fill, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!pause", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Pause, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!steps", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Steps, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!counters", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Counters, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!beat", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Beat, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!hang state", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::HangState, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!hang motion", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::HangMotion, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!hang", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!hang task", b));
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!dry 60", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Dry, b.command);
    TEST_ASSERT_EQUAL_UINT32(60, b.arg);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!estop-rx  50", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::EstopRx, b.command);
    TEST_ASSERT_EQUAL_UINT32(50, b.arg);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th stall 800", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThStall, b.command);
    TEST_ASSERT_EQUAL_UINT32(800, b.arg);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th heat 200", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThHeat, b.command);
    TEST_ASSERT_EQUAL_UINT32(200, b.arg);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th adc", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThAdc, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th estop", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThEstop, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!can", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Can, b.command);
}

void test_a_bad_bench_line_is_refused_and_a_long_stall_is_rejected()
{
    proto::BenchLine b;
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("G1 X1", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!assert", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!assert tas", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!assert tasks", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!dry", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!dry x", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!dry 12345", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!counters now", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!th stall 5 6", b));
    TEST_ASSERT_EQUAL(core::Status::Rejected, proto::parseBenchLine("!dry 201", b));
    TEST_ASSERT_EQUAL(core::Status::Rejected, proto::parseBenchLine("!estop-rx 201", b));
    TEST_ASSERT_EQUAL(core::Status::Rejected, proto::parseBenchLine("!th stall 801", b));
    TEST_ASSERT_EQUAL(core::Status::Rejected, proto::parseBenchLine("!th heat 246", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!th heat", b));
}

void test_the_bench_frame_carries_its_command_and_stall_and_is_not_a_link_message()
{
    const hal::CanFrame f = proto::makeBenchFrame(proto::BenchToolheadCommand::Stall, 800);
    TEST_ASSERT_TRUE(proto::isBenchFrame(f));
    TEST_ASSERT_EQUAL_UINT32(800, proto::benchStallMs(f));
    TEST_ASSERT_EQUAL_UINT8(2, f.data[0]);
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(f));
    TEST_ASSERT_TRUE(f.id >= 0x001 && f.id <= 0x3FF); // inside the filter of the toolhead
    TEST_ASSERT_FALSE(proto::isBenchFrame(proto::makeEstop(core::EstopReason::Console)));
}

void test_th_rx_asks_the_toolhead_for_its_count_of_dropped_frames()
{
    proto::BenchLine b;
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th rx", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThRxDropped, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!th rx 5", b));
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!tmc", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::Tmc, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!chop spread", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ChopSpread, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!chop stealth", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ChopStealth, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!chop", b));
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!wifi drop", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::WifiDrop, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!wifi", b));
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!wifi drop 5", b));
    const hal::CanFrame f = proto::makeBenchFrame(proto::BenchToolheadCommand::RxDropped, 0);
    TEST_ASSERT_TRUE(proto::isBenchFrame(f));
    TEST_ASSERT_EQUAL_UINT8(3, f.data[0]);
}

void test_the_reply_carries_the_count_and_is_neither_the_request_nor_a_link_message()
{
    const hal::CanFrame r = proto::makeBenchReply(0x01020304U);
    TEST_ASSERT_TRUE(proto::isBenchReply(r));
    TEST_ASSERT_EQUAL_UINT32(0x01020304U, proto::benchReplyValue(r));
    TEST_ASSERT_FALSE(proto::isBenchFrame(r));
    TEST_ASSERT_FALSE(
        proto::isBenchReply(proto::makeBenchFrame(proto::BenchToolheadCommand::Stall, 5)));
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(r));
    TEST_ASSERT_TRUE(r.id >= 0x001 && r.id <= 0x3FF);
    hal::CanFrame short_reply = r;
    short_reply.dlc = 3;
    TEST_ASSERT_FALSE(proto::isBenchReply(short_reply));
}

// #167: the measurement the watchdog of the toolhead is chosen from.
void test_th_pass_asks_for_the_longest_pass_which_is_kept_until_taken()
{
    proto::BenchLine b;
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th pass", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThPass, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!th pass 5", b));
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th queue", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThQueue, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!th queue 5", b));
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th drv", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThDriver, b.command);

    proto::LongestGap gap;
    gap.mark(1'000); // the first mark has nothing before it
    TEST_ASSERT_EQUAL_UINT32(0, gap.take());
    gap.mark(1'010);
    gap.mark(1'300);
    gap.mark(1'320);
    TEST_ASSERT_EQUAL_UINT32(290, gap.take());
    gap.mark(0xFFFFFFF0U);
    (void)gap.take();
    gap.mark(0x10U); // the counter of the toolhead wraps
    TEST_ASSERT_EQUAL_UINT32(0x20, gap.take());
}

// #95: one byte on the admin identifier of Katapult; the bench frame on it has three.
void test_the_boot_request_is_one_byte_and_is_not_a_bench_frame()
{
    const hal::CanFrame f = proto::makeBootRequest();
    TEST_ASSERT_EQUAL_UINT32(0x3F0, f.id);
    TEST_ASSERT_EQUAL_UINT8(1, f.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x02, f.data[0]);
    TEST_ASSERT_EQUAL(MessageType::BootRequest, proto::classify(f));
    TEST_ASSERT_FALSE(proto::isBenchFrame(f));
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(proto::makeBenchFrame(
                                                proto::BenchToolheadCommand::Stall, 5)));
    hal::CanFrame other = f;
    other.data[0] = 0x00;
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(other));
    other = f;
    other.dlc = 7; // the reboot of flashtool.py, with a UUID
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(other));
}

void test_th_boot_and_th_query_ask_for_the_bootloader_and_for_its_answer()
{
    proto::BenchLine b;
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th boot", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThBoot, b.command);
    TEST_ASSERT_EQUAL(core::Status::Ok, proto::parseBenchLine("!th query", b));
    TEST_ASSERT_EQUAL(proto::BenchCommand::ThQuery, b.command);
    TEST_ASSERT_EQUAL(core::Status::ParseError, proto::parseBenchLine("!th boot 1", b));

    const hal::CanFrame q = proto::makeBootloaderQuery();
    TEST_ASSERT_EQUAL_UINT32(0x3F0, q.id);
    TEST_ASSERT_EQUAL_UINT8(1, q.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x00, q.data[0]);
    TEST_ASSERT_EQUAL(MessageType::Unknown, proto::classify(q));

    hal::CanFrame r;
    r.id = 0x3F1;
    r.dlc = 8;
    r.data = {0x20, 0x42, 0x9E, 0x34, 0x9A, 0x71, 0x1A, 0x11};
    TEST_ASSERT_TRUE(proto::isBootloaderReply(r));
    TEST_ASSERT_FALSE(proto::isBenchReply(r));
    TEST_ASSERT_TRUE(proto::bootloaderUuid(r) == 0x429E349A711AULL);
    TEST_ASSERT_FALSE(proto::isBootloaderReply(proto::makeBenchReply(1)));
}

void test_the_frames_of_the_stream_round_trip()
{
    using namespace vertex::proto;
    TEST_ASSERT_TRUE(classify(makeResume()) == MessageType::Resume);
    TEST_ASSERT_TRUE(classify(makeStepBeat()) == MessageType::StepBeat);
    const auto anchor = makeStepAnchor(0x89AB'CDEFU, true);
    TEST_ASSERT_TRUE(classify(anchor) == MessageType::StepAnchor);
    TEST_ASSERT_EQUAL_HEX32(0x89AB'CDEFU, anchorTick(anchor));
    TEST_ASSERT_TRUE(anchorEnd(anchor));
    TEST_ASSERT_FALSE(anchorEnd(makeStepAnchor(1U, false)));
    const Segment sent{0x0FFF'FFFFU, -32767, 4095, true, 15};
    const auto frame = makeStepSegment(sent);
    TEST_ASSERT_TRUE(classify(frame) == MessageType::StepSegment);
    const Segment got = segmentOf(frame);
    TEST_ASSERT_EQUAL_UINT32(sent.interval, got.interval);
    TEST_ASSERT_EQUAL_INT16(sent.add, got.add);
    TEST_ASSERT_EQUAL_UINT16(sent.count, got.count);
    TEST_ASSERT_TRUE(got.reverse);
    TEST_ASSERT_EQUAL_UINT8(15, got.shift);
    TEST_ASSERT_FALSE(segmentOf(makeStepSegment({1U, 0, 1, false})).reverse);
    auto wrong = frame;
    wrong.dlc = 7;
    TEST_ASSERT_TRUE(classify(wrong) == MessageType::Unknown);
}

void test_a_stream_stop_carries_its_reason()
{
    using proto::StreamStop;
    for (const StreamStop r :
         {StreamStop::Deadline, StreamStop::LateStep, StreamStop::QueueFull,
          StreamStop::MapNotLocked, StreamStop::NoDriver, StreamStop::DriverLost}) {
        const hal::CanFrame f = proto::makeStreamStopped(r);
        TEST_ASSERT_TRUE(proto::classify(f) == MessageType::StreamStopped);
        TEST_ASSERT_TRUE(proto::streamStopOf(f) == r);
    }
    hal::CanFrame bad = proto::makeStreamStopped(StreamStop::Deadline);
    bad.data[0] = 0;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
    bad.data[0] = 7;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
    bad.data[0] = 1;
    bad.dlc = 0;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
}

void test_the_driver_message_carries_the_currents_and_the_enable()
{
    const hal::CanFrame f = proto::makeDriver(600, 300, true);
    TEST_ASSERT_EQUAL_UINT32(0x012, f.id);
    TEST_ASSERT_TRUE(proto::classify(f) == MessageType::Driver);
    TEST_ASSERT_EQUAL_UINT16(600, proto::driverRunMa(f));
    TEST_ASSERT_EQUAL_UINT16(300, proto::driverHoldMa(f));
    TEST_ASSERT_TRUE(proto::driverEnabled(f));
    TEST_ASSERT_FALSE(proto::driverEnabled(proto::makeDriver(600, 300, false)));
    hal::CanFrame bad = f;
    bad.data[4] = 2;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
    bad = f;
    bad.dlc = 4;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
}

void test_the_fan_message_carries_the_duty_the_minimum_and_the_kick()
{
    const hal::CanFrame f = proto::makeFan(128, 51, 300);
    TEST_ASSERT_EQUAL_UINT32(0x013, f.id);
    TEST_ASSERT_TRUE(proto::classify(f) == MessageType::Fan);
    TEST_ASSERT_EQUAL_UINT8(128, proto::fanDuty(f));
    TEST_ASSERT_EQUAL_UINT8(51, proto::fanMinDuty(f));
    TEST_ASSERT_EQUAL_UINT16(300, proto::fanKickMs(f));
    hal::CanFrame bad = f;
    bad.dlc = 3;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
}

void test_the_heat_message_carries_the_target_and_the_gains()
{
    const hal::CanFrame f = proto::makeHeat(245, 20.5f, 0.0f, 1000.0f);
    TEST_ASSERT_EQUAL_UINT32(0x014, f.id);
    TEST_ASSERT_TRUE(proto::classify(f) == MessageType::Heat);
    TEST_ASSERT_EQUAL_UINT8(245, proto::heatCelsius(f));
    TEST_ASSERT_EQUAL_FLOAT(20.5f, proto::heatKp(f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, proto::heatKi(f));
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, proto::heatKd(f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f / 128.0f, 1.08f, proto::heatKi(proto::makeHeat(0, 0, 1.08f, 0)));
    hal::CanFrame bad = f;
    bad.dlc = 7;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
    TEST_ASSERT_FALSE(proto::heatCalibrate(f));
    TEST_ASSERT_TRUE(proto::heatCalibrate(proto::makeHeat(200, 0, 0, 0, true)));
}

void test_the_result_of_a_calibration_carries_the_gains()
{
    const hal::CanFrame f = proto::makePidResult(20.4f, 1.53f, 76.5f);
    TEST_ASSERT_EQUAL_UINT32(0x016, f.id);
    TEST_ASSERT_TRUE(proto::classify(f) == MessageType::PidResult);
    TEST_ASSERT_FLOAT_WITHIN(1.0f / 128.0f, 20.4f, proto::pidResultGain(f, 0));
    TEST_ASSERT_FLOAT_WITHIN(1.0f / 128.0f, 1.53f, proto::pidResultGain(f, 1));
    TEST_ASSERT_FLOAT_WITHIN(1.0f / 128.0f, 76.5f, proto::pidResultGain(f, 2));
    // Held at the highest the field can say, which the configuration refuses.
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1023.98f,
                             proto::pidResultGain(proto::makePidResult(5000.0f, 0, 0), 0));
    hal::CanFrame bad = f;
    bad.dlc = 5;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
}

void test_the_temp_message_carries_the_temperature_and_the_duty()
{
    const hal::CanFrame f = proto::makeTemp(200.14f, 87);
    TEST_ASSERT_EQUAL_UINT32(0x015, f.id);
    TEST_ASSERT_TRUE(proto::classify(f) == MessageType::Temp);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 200.1f, proto::tempCelsius(f));
    TEST_ASSERT_EQUAL_UINT8(87, proto::tempDuty(f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -12.3f, proto::tempCelsius(proto::makeTemp(-12.3f, 0)));
    hal::CanFrame bad = f;
    bad.dlc = 2;
    TEST_ASSERT_TRUE(proto::classify(bad) == MessageType::Unknown);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_temp_message_carries_the_temperature_and_the_duty);
    RUN_TEST(test_the_heat_message_carries_the_target_and_the_gains);
    RUN_TEST(test_the_fan_message_carries_the_duty_the_minimum_and_the_kick);
    RUN_TEST(test_the_frames_of_the_stream_round_trip);
    RUN_TEST(test_a_stream_stop_carries_its_reason);
    RUN_TEST(test_the_driver_message_carries_the_currents_and_the_enable);
    RUN_TEST(test_ids_are_in_priority_order);
    RUN_TEST(test_every_message_classifies_as_itself);
    RUN_TEST(test_the_interrupt_predicate_accepts_only_a_whole_estop);
    RUN_TEST(test_a_frame_of_the_wrong_length_is_unknown);
    RUN_TEST(test_an_unrelated_identifier_is_unknown);
    RUN_TEST(test_hello_carries_the_version_little_endian);
    RUN_TEST(test_the_toolhead_hello_carries_its_state_after_the_version);
    RUN_TEST(test_the_dropped_frames_of_the_toolhead_are_carried_as_a_count);
    RUN_TEST(test_a_toolhead_hello_without_a_state_or_with_an_unknown_one_is_ignored);
    RUN_TEST(test_sync_carries_the_low_32_bits_of_the_time);
    RUN_TEST(test_sync_and_follow_up_carry_a_number);
    RUN_TEST(test_the_toolhead_hello_says_whether_it_is_synced);
    RUN_TEST(test_estop_carries_its_reason);
    RUN_TEST(test_the_latch_keeps_the_first_reason_and_never_clears);
    RUN_TEST(test_every_bench_command_parses);
    RUN_TEST(test_a_bad_bench_line_is_refused_and_a_long_stall_is_rejected);
    RUN_TEST(test_the_bench_frame_carries_its_command_and_stall_and_is_not_a_link_message);
    RUN_TEST(test_th_rx_asks_the_toolhead_for_its_count_of_dropped_frames);
    RUN_TEST(test_the_reply_carries_the_count_and_is_neither_the_request_nor_a_link_message);
    RUN_TEST(test_th_pass_asks_for_the_longest_pass_which_is_kept_until_taken);
    RUN_TEST(test_the_boot_request_is_one_byte_and_is_not_a_bench_frame);
    RUN_TEST(test_the_result_of_a_calibration_carries_the_gains);
    RUN_TEST(test_th_boot_and_th_query_ask_for_the_bootloader_and_for_its_answer);
    return UNITY_END();
}
