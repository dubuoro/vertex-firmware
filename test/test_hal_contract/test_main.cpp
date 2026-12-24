// Contract tests of the hal seams (conventions §11, #70) against the host fakes. Each test uses
// the interface for what the contract states and the fake's control side only to drive it, so
// the same assertions can later run against the real driver on the bench.
#include <csetjmp>
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"

using namespace vertex;
using core::Status;
using core::Tick;
using core::Ticks;

namespace
{
std::jmp_buf g_escape;
}

extern "C" [[noreturn]] void vertex_assert_failed(uint32_t, const char*, uint32_t)
{
    std::longjmp(g_escape, 1);
}

void setUp() {}
void tearDown() {}

namespace
{

template <typename F>
bool asserts(F f)
{
    if (setjmp(g_escape) == 0) {
        f();
        return false;
    }
    return true;
}

hal::CanFrame frame(uint32_t id, uint8_t first)
{
    hal::CanFrame f;
    f.id = id;
    f.dlc = 1;
    f.data[0] = first;
    return f;
}

// A step filler that stamps each buffer with a running number.
class CountingFiller
{
  public:
    hal::StepFiller filler() { return {&fill, this}; }
    uint32_t calls = 0;

  private:
    static void fill(void* self, uint8_t* buffer)
    {
        buffer[0] = static_cast<uint8_t>(static_cast<CountingFiller*>(self)->calls++);
    }
};

} // namespace

// --- ITickSource ---
void test_tick_never_goes_backwards()
{
    host::FakeTickSource fake;
    const hal::ITickSource& clock = fake;
    const Tick before = clock.now();
    fake.advance(Ticks(5));
    TEST_ASSERT_TRUE(!(clock.now() < before));
    TEST_ASSERT_EQUAL_UINT64(5, clock.now().count());
}

// --- ICanBus ---
void test_can_frames_arrive_in_order()
{
    host::VirtualCanBus bus;
    hal::ICanBus& a = bus.a();
    hal::ICanBus& b = bus.b();
    TEST_ASSERT_EQUAL(Status::Ok, a.send(frame(0x10, 1)));
    TEST_ASSERT_EQUAL(Status::Ok, a.send(frame(0x11, 2)));
    hal::CanFrame got;
    TEST_ASSERT_TRUE(b.receive(got));
    TEST_ASSERT_EQUAL_UINT32(0x10, got.id);
    TEST_ASSERT_TRUE(b.receive(got));
    TEST_ASSERT_EQUAL_UINT32(0x11, got.id);
    TEST_ASSERT_FALSE(b.receive(got));
}

void test_can_node_does_not_see_its_own_frames()
{
    host::VirtualCanBus bus;
    hal::CanFrame got;
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(frame(1, 0)));
    TEST_ASSERT_FALSE(bus.a().receive(got));
}

void test_can_full_queue_reports_tx_full_and_keeps_what_it_took()
{
    host::VirtualCanBus bus;
    for (size_t i = 0; i < host::CanQueue::DEPTH; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(frame(1, static_cast<uint8_t>(i))));
    }
    TEST_ASSERT_EQUAL(Status::TxFull, bus.a().send(frame(2, 0)));
    hal::CanFrame got;
    TEST_ASSERT_TRUE(bus.b().receive(got));
    TEST_ASSERT_EQUAL_UINT8(0, got.data[0]);
}

void test_can_cut_wires_hold_the_frames_and_deliver_them_in_order()
{
    host::VirtualCanBus bus;
    bus.cut();
    for (uint8_t i = 0; i < 8; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(frame(1, i)));
    }
    TEST_ASSERT_EQUAL(Status::TxFull, bus.a().send(frame(1, 8)));
    hal::CanFrame got;
    TEST_ASSERT_FALSE(bus.b().receive(got));
    bus.restore();
    for (uint8_t i = 0; i < 8; ++i) {
        TEST_ASSERT_TRUE(bus.b().receive(got));
        TEST_ASSERT_EQUAL_UINT8(i, got.data[0]);
    }
    TEST_ASSERT_FALSE(bus.b().receive(got));
}

void test_can_bus_off_refuses_send_until_recovered()
{
    host::VirtualCanBus bus;
    bus.a().forceState(hal::CanBusState::BusOff);
    hal::ICanBus& a = bus.a();
    TEST_ASSERT_EQUAL(Status::BusOff, a.send(frame(1, 0)));
    TEST_ASSERT_EQUAL(Status::Ok, a.recover());
    TEST_ASSERT_EQUAL(hal::CanBusState::Active, a.state());
    TEST_ASSERT_EQUAL(Status::Ok, a.send(frame(1, 0)));
}

void test_can_stamps_the_reception_and_the_transmit_done()
{
    host::VirtualCanBus bus;
    host::FakeTickSource sender;
    host::FakeTickSource receiver;
    sender.advance(core::Ticks(100));
    receiver.advance(core::Ticks(7'000));
    bus.a().setClock(sender);
    bus.b().setClock(receiver);
    uint32_t tick = 0;
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(frame(1, 0)));
    TEST_ASSERT_FALSE(bus.a().takeTxTick(tick)); // not asked for
    hal::CanFrame stamped = frame(2, 0);
    stamped.stamp_tx = true;
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(stamped));
    TEST_ASSERT_TRUE(bus.a().takeTxTick(tick));
    TEST_ASSERT_EQUAL_UINT32(100, tick);
    TEST_ASSERT_FALSE(bus.a().takeTxTick(tick)); // once
    hal::CanFrame got;
    TEST_ASSERT_TRUE(bus.b().receive(got));
    TEST_ASSERT_EQUAL_UINT32(7'000, got.rx_tick);
    bus.a().loseNextFrame();
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(stamped));
    TEST_ASSERT_FALSE(bus.a().takeTxTick(tick));
}

// The tick is of the last frame asked for: an older one is not to be paired with it.
void test_can_a_newer_stamped_frame_drops_the_older_tick()
{
    host::VirtualCanBus bus;
    hal::CanFrame stamped = frame(2, 0);
    stamped.stamp_tx = true;
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(stamped));
    bus.cut();
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().send(stamped)); // waits in the controller
    uint32_t tick = 0;
    TEST_ASSERT_FALSE(bus.a().takeTxTick(tick));
}

void test_can_recover_from_passive_does_nothing()
{
    host::VirtualCanBus bus;
    bus.a().forceState(hal::CanBusState::Passive);
    TEST_ASSERT_EQUAL(Status::Ok, bus.a().recover());
    TEST_ASSERT_EQUAL(hal::CanBusState::Passive, bus.a().state());
}

void test_can_dlc_above_eight_asserts()
{
    host::VirtualCanBus bus;
    hal::CanFrame f;
    f.dlc = 9;
    TEST_ASSERT_TRUE(asserts([&] { (void)bus.a().send(f); }));
}

// --- IDriverEnable ---
void test_driver_is_disabled_from_reset_and_disable_is_idempotent()
{
    host::FakeDriverEnable fake;
    hal::IDriverEnable& line = fake;
    TEST_ASSERT_FALSE(line.enabled());
    line.enable();
    TEST_ASSERT_TRUE(line.enabled());
    line.disable();
    line.disable();
    TEST_ASSERT_FALSE(line.enabled());
}

// --- IWatchdog ---
void test_watchdog_expires_without_feed_and_not_with_it()
{
    host::FakeTickSource clock;
    host::FakeWatchdog fake(clock);
    hal::IWatchdog& dog = fake;
    TEST_ASSERT_FALSE(fake.expired()); // not started: never
    TEST_ASSERT_EQUAL(Status::Ok, dog.start(Ticks(100)));
    clock.advance(Ticks(99));
    TEST_ASSERT_FALSE(fake.expired());
    dog.feed();
    clock.advance(Ticks(99));
    TEST_ASSERT_FALSE(fake.expired());
    clock.advance(Ticks(1));
    TEST_ASSERT_TRUE(fake.expired());
}

void test_watchdog_cannot_be_started_twice_or_with_zero_timeout()
{
    host::FakeTickSource clock;
    host::FakeWatchdog fake(clock);
    hal::IWatchdog& dog = fake;
    TEST_ASSERT_TRUE(asserts([&] { (void)dog.start(Ticks(0)); }));
    TEST_ASSERT_EQUAL(Status::Ok, dog.start(Ticks(10)));
    TEST_ASSERT_EQUAL(Status::AlreadyStarted, dog.start(Ticks(20)));
}

// --- IBoardReset ---
void test_reset_is_visible_to_the_test()
{
    host::FakeBoardReset fake;
    hal::IBoardReset& reset = fake;
    reset.reset();
    TEST_ASSERT_EQUAL_UINT32(1, fake.count());
}

// --- IStepOutput ---
void test_step_start_prefills_every_buffer_then_refills_one_per_buffer_finished()
{
    host::FakeStepOutput fake;
    hal::IStepOutput& out = fake;
    CountingFiller filler;
    TEST_ASSERT_EQUAL(Status::Ok, out.start(filler.filler()));
    TEST_ASSERT_EQUAL_UINT32(hal::STEP_BUFFER_COUNT, filler.calls);
    fake.advance(3);
    TEST_ASSERT_EQUAL_UINT32(hal::STEP_BUFFER_COUNT + 3, filler.calls);
}

void test_the_start_tick_is_the_instant_of_start()
{
    host::FakeTickSource clock;
    host::FakeStepOutput fake;
    fake.setClock(clock);
    hal::IStepOutput& out = fake;
    CountingFiller filler;
    clock.advance(core::Ticks(500));
    TEST_ASSERT_EQUAL(Status::Ok, out.start(filler.filler()));
    clock.advance(core::Ticks(100));
    TEST_ASSERT_EQUAL_UINT64(500, out.startTick().count());
}

void test_step_abort_stops_the_fills_and_allows_a_new_start()
{
    host::FakeStepOutput fake;
    hal::IStepOutput& out = fake;
    CountingFiller filler;
    TEST_ASSERT_EQUAL(Status::Ok, out.start(filler.filler()));
    TEST_ASSERT_EQUAL(Status::Rejected, out.start(filler.filler())); // while running
    out.abort();
    out.abort(); // idempotent
    TEST_ASSERT_FALSE(out.running());
    const uint32_t after_abort = filler.calls;
    fake.advance(5);
    TEST_ASSERT_EQUAL_UINT32(after_abort, filler.calls);
    TEST_ASSERT_EQUAL(Status::Ok, out.start(filler.filler()));
}

// --- IBlobStore ---
void test_blob_unwritten_copy_reads_as_erased()
{
    host::FakeBlobStore fake;
    hal::IBlobStore& store = fake;
    uint8_t buf[4] = {0, 0, 0, 0};
    TEST_ASSERT_EQUAL(Status::Ok, store.read(0, buf, sizeof buf));
    for (uint8_t b : buf) {
        TEST_ASSERT_EQUAL_UINT8(0xFF, b);
    }
}

void test_blob_copies_are_independent_and_io_error_is_reported()
{
    host::FakeBlobStore fake;
    hal::IBlobStore& store = fake;
    const uint8_t one[2] = {1, 2};
    fake.load(1, one, sizeof one);
    uint8_t buf[2] = {0, 0};
    TEST_ASSERT_EQUAL(Status::Ok, store.read(1, buf, sizeof buf));
    TEST_ASSERT_EQUAL_UINT8(1, buf[0]);
    TEST_ASSERT_EQUAL(Status::Ok, store.read(0, buf, sizeof buf));
    TEST_ASSERT_EQUAL_UINT8(0xFF, buf[0]);
    fake.failReads(true);
    TEST_ASSERT_EQUAL(Status::IoError, store.read(0, buf, sizeof buf));
}

void test_blob_copy_index_out_of_range_asserts()
{
    host::FakeBlobStore fake;
    hal::IBlobStore& store = fake;
    uint8_t buf[1];
    TEST_ASSERT_TRUE(asserts([&] { (void)store.read(hal::BLOB_COPY_COUNT, buf, 1); }));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_tick_never_goes_backwards);
    RUN_TEST(test_can_frames_arrive_in_order);
    RUN_TEST(test_can_node_does_not_see_its_own_frames);
    RUN_TEST(test_can_full_queue_reports_tx_full_and_keeps_what_it_took);
    RUN_TEST(test_can_cut_wires_hold_the_frames_and_deliver_them_in_order);
    RUN_TEST(test_can_bus_off_refuses_send_until_recovered);
    RUN_TEST(test_can_a_newer_stamped_frame_drops_the_older_tick);
    RUN_TEST(test_can_recover_from_passive_does_nothing);
    RUN_TEST(test_can_stamps_the_reception_and_the_transmit_done);
    RUN_TEST(test_can_dlc_above_eight_asserts);
    RUN_TEST(test_driver_is_disabled_from_reset_and_disable_is_idempotent);
    RUN_TEST(test_watchdog_expires_without_feed_and_not_with_it);
    RUN_TEST(test_watchdog_cannot_be_started_twice_or_with_zero_timeout);
    RUN_TEST(test_reset_is_visible_to_the_test);
    RUN_TEST(test_step_start_prefills_every_buffer_then_refills_one_per_buffer_finished);
    RUN_TEST(test_step_abort_stops_the_fills_and_allows_a_new_start);
    RUN_TEST(test_the_start_tick_is_the_instant_of_start);
    RUN_TEST(test_blob_unwritten_copy_reads_as_erased);
    RUN_TEST(test_blob_copies_are_independent_and_io_error_is_reported);
    RUN_TEST(test_blob_copy_index_out_of_range_asserts);
    return UNITY_END();
}
