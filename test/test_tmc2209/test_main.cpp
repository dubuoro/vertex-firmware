// Host test of the TMC2209 protocol and setup (proto/Tmc2209.hpp) against the fake of three
// drivers.
#include <unity.h>

#include "../../targets/host/platform/AssertFailed.hpp"
#include "../../targets/host/platform/Fakes.hpp"

using namespace vertex;
using core::Status;
namespace t = proto::tmc2209;

void setUp() {}
void tearDown() {}

namespace
{

// The CRC written as the standard CRC-8 (polynomial 0x07) over bit-reflected input bytes, which is
// what "least significant bit first" means: a different formulation from the one under test.
uint8_t reflect(uint8_t b)
{
    uint8_t r = 0;
    for (int i = 0; i < 8; ++i) {
        r = static_cast<uint8_t>((r << 1) | ((b >> i) & 1));
    }
    return r;
}
uint8_t referenceCrc(const uint8_t* data, size_t n)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc = static_cast<uint8_t>(crc ^ reflect(data[i]));
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<uint8_t>((crc & 0x80) != 0 ? (crc << 1) ^ 0x07 : crc << 1);
        }
    }
    return crc;
}

} // namespace

void test_crc_matches_the_reference_formulation()
{
    const uint8_t a[] = {0x05, 0x00, 0x06};
    const uint8_t b[] = {0x05, 0x02, 0xEC, 0x10, 0x00, 0x00, 0x53};
    TEST_ASSERT_EQUAL_UINT8(referenceCrc(a, sizeof a), t::crc8(a, sizeof a));
    TEST_ASSERT_EQUAL_UINT8(referenceCrc(b, sizeof b), t::crc8(b, sizeof b));
}

void test_datagrams_have_the_documented_layout()
{
    const t::WriteDatagram w = t::makeWrite(2, t::REG_CHOPCONF, 0x1000'0053U);
    TEST_ASSERT_EQUAL_UINT8(0x05, w[0]);
    TEST_ASSERT_EQUAL_UINT8(2, w[1]);
    TEST_ASSERT_EQUAL_UINT8(0xEC, w[2]); // the register with the write bit
    TEST_ASSERT_EQUAL_UINT8(0x10, w[3]); // big-endian value
    TEST_ASSERT_EQUAL_UINT8(0x53, w[6]);
    TEST_ASSERT_EQUAL_UINT8(t::crc8(w.data(), 7), w[7]);
    const t::ReadRequest r = t::makeRead(1, t::REG_IFCNT);
    TEST_ASSERT_EQUAL_UINT8(t::crc8(r.data(), 3), r[3]);
}

void test_a_reply_is_checked_for_sync_register_and_crc()
{
    uint32_t value = 0;
    t::ReadReply reply = {0x05, 0xFF, t::REG_GCONF, 0, 0, 1, 0x41, 0};
    reply[7] = t::crc8(reply.data(), 7);
    TEST_ASSERT_EQUAL(Status::Ok, t::parseReply(reply, t::REG_GCONF, value));
    TEST_ASSERT_EQUAL_UINT32(0x141, value);
    TEST_ASSERT_EQUAL(Status::DriverReply, t::parseReply(reply, t::REG_CHOPCONF, value));
    t::ReadReply bad = reply;
    bad[6] ^= 1;
    TEST_ASSERT_EQUAL(Status::DriverReply, t::parseReply(bad, t::REG_GCONF, value));
    bad = reply;
    bad[0] = 0x06;
    TEST_ASSERT_EQUAL(Status::DriverReply, t::parseReply(bad, t::REG_GCONF, value));
}

// DRV_STATUS holds the current scale in bits 16 to 20 and the standstill flag in bit 31.
void test_the_current_scale_is_read_from_drv_status()
{
    host::FakeTmc2209Bus bus;
    bus.setDrvStatus(1, (1UL << 31U) | (7UL << 16U) | 0xE00U);
    uint8_t scale = 0;
    bool standstill = false;
    TEST_ASSERT_EQUAL(Status::Ok, t::readCurrentScale(bus, 1, scale, standstill));
    TEST_ASSERT_EQUAL_UINT8(7, scale);
    TEST_ASSERT_TRUE(standstill);
    bus.setDrvStatus(1, 15UL << 16U);
    TEST_ASSERT_EQUAL(Status::Ok, t::readCurrentScale(bus, 1, scale, standstill));
    TEST_ASSERT_EQUAL_UINT8(15, scale);
    TEST_ASSERT_FALSE(standstill);
}

void test_the_chopper_mode_changes_one_bit_of_gconf()
{
    host::FakeTmc2209Bus bus;
    const uint32_t before = bus.gconf(2);
    TEST_ASSERT_EQUAL(Status::Ok, t::setSpreadCycle(bus, 2, true));
    TEST_ASSERT_EQUAL_UINT32(before | t::GCONF_EN_SPREADCYCLE, bus.gconf(2));
    TEST_ASSERT_EQUAL(Status::Ok, t::setSpreadCycle(bus, 2, false));
    TEST_ASSERT_EQUAL_UINT32(before, bus.gconf(2));
}

void test_irun_follows_the_current_with_a_110_milliohm_sense_resistor()
{
    TEST_ASSERT_EQUAL_UINT8(15,
                            t::irunFor(880, 110)); // the value of the phase 0 spike, about 0.88 A
    TEST_ASSERT_EQUAL_UINT8(10, t::irunFor(600, 110));
    TEST_ASSERT_EQUAL_UINT8(0, t::irunFor(0, 110));
    TEST_ASSERT_EQUAL_UINT8(31, t::irunFor(3000, 110)); // clamped to the register
}

void test_the_three_drivers_start_in_the_microstep_their_pins_give()
{
    host::FakeTmc2209Bus bus;
    TEST_ASSERT_EQUAL_UINT32(5, bus.mres(0)); // 1/8
    TEST_ASSERT_EQUAL_UINT32(3, bus.mres(1)); // 1/32
    TEST_ASSERT_EQUAL_UINT32(2, bus.mres(2)); // 1/64
}

void test_configure_sets_1_16_and_the_current_and_keeps_the_other_bits()
{
    host::FakeTmc2209Bus bus;
    const uint32_t gconf_before = bus.gconf(1);
    const uint32_t chop_before = bus.chopconf(1);
    TEST_ASSERT_EQUAL(Status::Ok, t::configure(bus, 1, 880, 440, 110));
    TEST_ASSERT_EQUAL_UINT32(t::MRES_16, bus.mres(1));
    TEST_ASSERT_TRUE((gconf_before & t::GCONF_I_SCALE_ANALOG) != 0); // the reset value
    TEST_ASSERT_EQUAL_UINT32((gconf_before & ~t::GCONF_I_SCALE_ANALOG) | t::GCONF_PDN_DISABLE |
                                 t::GCONF_MSTEP_REG_SELECT,
                             bus.gconf(1));
    TEST_ASSERT_EQUAL_UINT32(chop_before & ~t::CHOPCONF_MRES_MASK,
                             bus.chopconf(1) & ~t::CHOPCONF_MRES_MASK);
    TEST_ASSERT_EQUAL_UINT32((6U << 16U) | (15U << 8U) | 7U, bus.ihold_irun(1));
    TEST_ASSERT_EQUAL_UINT32(4, bus.ifcnt(1)); // GCONF, CHOPCONF, IHOLD_IRUN, GSTAT, each once
    TEST_ASSERT_EQUAL(Status::Ok, t::checkPowered(bus, 1));
    TEST_ASSERT_EQUAL(Status::DriverReset, t::checkPowered(bus, 0)); // never configured
    TEST_ASSERT_EQUAL_UINT32(0, bus.ifcnt(0));
    TEST_ASSERT_EQUAL_UINT32(5, bus.mres(0)); // another address is left alone
}

void test_the_hold_current_has_a_setting_of_its_own()
{
    host::FakeTmc2209Bus bus;
    TEST_ASSERT_EQUAL(Status::Ok, t::configure(bus, 0, 880, 200, 110));
    TEST_ASSERT_EQUAL_UINT32((6U << 16U) | (15U << 8U) | 3U, bus.ihold_irun(0));
}

// At 110 mOhm the full scale of IRUN is about 1.77 A: more is refused, not cut to it.
void test_a_current_the_driver_cannot_reach_is_refused_before_any_write()
{
    host::FakeTmc2209Bus bus;
    TEST_ASSERT_EQUAL(Status::CurrentRange, t::configure(bus, 0, 2500, 1800, 110));
    TEST_ASSERT_EQUAL(Status::CurrentRange, t::configure(bus, 0, 880, 1850, 110));
    TEST_ASSERT_EQUAL_UINT32(0, bus.ifcnt(0));
    TEST_ASSERT_EQUAL_UINT32(5, bus.mres(0));
    TEST_ASSERT_EQUAL(Status::Ok, t::configure(bus, 0, 1760, 880, 110));
    TEST_ASSERT_EQUAL_UINT32((6U << 16U) | (31U << 8U) | 15U, bus.ihold_irun(0));
}

void test_a_driver_that_does_not_answer_is_an_io_error()
{
    host::FakeTmc2209Bus bus;
    bus.silence(2);
    TEST_ASSERT_EQUAL(Status::IoError, t::configure(bus, 2, 880, 440, 110));
    TEST_ASSERT_EQUAL(Status::IoError, t::configure(bus, 3, 880, 440, 110)); // no such address
}

void test_a_driver_that_does_not_take_the_write_is_a_mismatch_and_changes_nothing()
{
    host::FakeTmc2209Bus bus;
    bus.ignoreWrites(true);
    TEST_ASSERT_EQUAL(Status::DriverMismatch, t::configure(bus, 0, 880, 440, 110));
    TEST_ASSERT_EQUAL_UINT32(5, bus.mres(0));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_crc_matches_the_reference_formulation);
    RUN_TEST(test_datagrams_have_the_documented_layout);
    RUN_TEST(test_a_reply_is_checked_for_sync_register_and_crc);
    RUN_TEST(test_irun_follows_the_current_with_a_110_milliohm_sense_resistor);
    RUN_TEST(test_the_three_drivers_start_in_the_microstep_their_pins_give);
    RUN_TEST(test_configure_sets_1_16_and_the_current_and_keeps_the_other_bits);
    RUN_TEST(test_the_current_scale_is_read_from_drv_status);
    RUN_TEST(test_the_chopper_mode_changes_one_bit_of_gconf);
    RUN_TEST(test_the_hold_current_has_a_setting_of_its_own);
    RUN_TEST(test_a_current_the_driver_cannot_reach_is_refused_before_any_write);
    RUN_TEST(test_a_driver_that_does_not_answer_is_an_io_error);
    RUN_TEST(test_a_driver_that_does_not_take_the_write_is_a_mismatch_and_changes_nothing);
    return UNITY_END();
}
