// Host test of the persisted configuration (#34 round trip, #25 criterion 2, ADR 0003): the blob,
// its refusals and the choice between two copies, including a power cut at every byte of a write.
#include <cstdio>
#include <cstring>
#include <unity.h>

#include "vertex/storage/MachineConfigBlob.hpp"

using namespace vertex;
using core::MachineConfig;
using core::Status;
using namespace vertex::storage;

void setUp() {}
void tearDown() {}

namespace
{

uint8_t st(Status s)
{
    return static_cast<uint8_t>(s);
}

// Every field has a value of its own, so a swapped or dropped field shows in the comparison.
MachineConfig sample(float base)
{
    MachineConfig c = {};
    float v = base;
    for (core::AxisConfig& a : c.axes) {
        a.steps_per_mm = v += 1.0F;
        a.invert_direction = static_cast<int>(v) % 2 == 0;
        a.min_mm = v += 1.0F;
        a.max_mm = v += 1.0F;
        a.max_speed_mm_s = v += 1.0F;
        a.max_accel_mm_s2 = v += 1.0F;
        a.run_current_ma = static_cast<uint16_t>(500 + static_cast<int>(v));
        a.hold_current_ma = static_cast<uint16_t>(200 + static_cast<int>(v));
        a.homing_fast_mm_s = v += 1.0F;
        a.homing_slow_mm_s = v += 1.0F;
        a.homing_retract_mm = v += 1.0F;
    }
    for (core::HeaterConfig* h : {&c.bed, &c.hotend}) {
        h->thermistor_beta = v += 1.0F;
        h->thermistor_r25_ohm = v += 1.0F;
        h->pid_kp = v += 1.0F;
        h->pid_ki = v += 1.0F;
        h->pid_kd = v += 1.0F;
    }
    c.bed_max_temp_c = v += 1.0F;
    c.extruder_steps_per_mm = v += 1.0F;
    c.extruder_run_current_ma = static_cast<uint16_t>(300 + static_cast<int>(v));
    c.extruder_hold_current_ma = static_cast<uint16_t>(100 + static_cast<int>(v));
    c.extruder_max_speed_mm_s = v += 1.0F;
    c.extruder_max_accel_mm_s2 = v += 1.0F;
    c.extruder_max_jump_mm_s = v += 1.0F;
    c.pressure_advance_max_s = v += 1.0F;
    c.part_fan_min_duty = v += 1.0F;
    c.part_fan_kick_ms = static_cast<uint16_t>(500 + static_cast<int>(v));
    return c;
}

bool sameFields(const MachineConfig& x, const MachineConfig& y)
{
    // Equal through the encoding, so padding is not compared.
    uint8_t a[PAYLOAD_SIZE];
    uint8_t b[PAYLOAD_SIZE];
    (void)encodePayload(x, a);
    (void)encodePayload(y, b);
    return std::memcmp(a, b, PAYLOAD_SIZE) == 0;
}

// Sets the CRC of a blob that was edited, so that the check under test is the only one that fails.
void reseal(BlobBytes& blob)
{
    const uint32_t crc = crc32(blob.data(), BLOB_SIZE - 4);
    for (size_t i = 0; i < 4; ++i) {
        blob[BLOB_SIZE - 4 + i] = static_cast<uint8_t>(crc >> (8U * i));
    }
}

} // namespace

void test_crc32_matches_the_standard_check_value()
{
    const uint8_t text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926U, crc32(text, sizeof text));
}

void test_the_encoder_writes_exactly_the_payload_size()
{
    uint8_t buf[PAYLOAD_SIZE + 8];
    std::memset(buf, 0xAA, sizeof buf);
    TEST_ASSERT_EQUAL_UINT32(PAYLOAD_SIZE, encodePayload(sample(1.0F), buf));
    for (size_t i = PAYLOAD_SIZE; i < sizeof buf; ++i) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, buf[i]);
    }
}

void test_a_configuration_round_trips_through_its_stored_form()
{
    const MachineConfig in = sample(10.0F);
    const BlobBytes blob = writeBlob(in, 7);
    MachineConfig out = {};
    uint32_t sequence = 0;
    TEST_ASSERT_EQUAL_UINT8(st(Status::Ok), st(readBlob(blob, out, sequence)));
    TEST_ASSERT_EQUAL_UINT32(7, sequence);
    TEST_ASSERT_TRUE(sameFields(in, out));
    // The decoded values are those that were put in, one by one.
    TEST_ASSERT_EQUAL_FLOAT(in.axes[2].homing_retract_mm, out.axes[2].homing_retract_mm);
    TEST_ASSERT_EQUAL_FLOAT(in.hotend.pid_kd, out.hotend.pid_kd);
    TEST_ASSERT_EQUAL_UINT16(in.axes[0].run_current_ma, out.axes[0].run_current_ma);
    TEST_ASSERT_EQUAL_UINT16(in.axes[0].hold_current_ma, out.axes[0].hold_current_ma);
    TEST_ASSERT_EQUAL_UINT16(in.extruder_run_current_ma, out.extruder_run_current_ma);
    TEST_ASSERT_EQUAL_UINT16(in.extruder_hold_current_ma, out.extruder_hold_current_ma);
    TEST_ASSERT_EQUAL(in.axes[1].invert_direction, out.axes[1].invert_direction);
}

void test_each_kind_of_damage_has_its_own_status()
{
    MachineConfig out = {};
    uint32_t sequence = 0;

    BlobBytes bad_magic = writeBlob(sample(1.0F), 1);
    bad_magic[0] ^= 0xFFU;
    reseal(bad_magic);
    TEST_ASSERT_EQUAL_UINT8(st(Status::BlobMagic), st(readBlob(bad_magic, out, sequence)));

    for (const uint8_t version : {uint8_t{0}, uint8_t{FORMAT_VERSION + 1}}) {
        BlobBytes other = writeBlob(sample(1.0F), 1);
        other[4] = version; // low byte of format_version
        reseal(other);
        TEST_ASSERT_EQUAL_UINT8(st(Status::BlobVersion), st(readBlob(other, out, sequence)));
    }

    BlobBytes bad_size = writeBlob(sample(1.0F), 1);
    bad_size[6] = static_cast<uint8_t>(bad_size[6] + 1U); // low byte of payload_size
    reseal(bad_size);
    TEST_ASSERT_EQUAL_UINT8(st(Status::BlobSize), st(readBlob(bad_size, out, sequence)));
}

// The bytes that tools/make_config_blob.py writes for the same values; its test holds them too.
void test_the_blob_is_the_one_the_script_writes()
{
    const core::AxisConfig axis = {80.0F, false, 0.0F,  220.0F, 300.0F, 3000.0F,
                                   880,   440,   25.0F, 5.0F,   4.0F};
    const core::HeaterConfig heater = {3950.0F, 100'000.0F, 20.0F, 1.0F, 100.0F};
    const MachineConfig config = {{axis, axis, axis},
                                  heater,
                                  110.0F,
                                  heater,
                                  400.0F,
                                  600,
                                  300,
                                  30.0F,
                                  1000.0F,
                                  5.0F,
                                  0.1F,
                                  0.2F,
                                  100};
    const char* expected = "565458430500b900010000000000a042000000000000005c430000964300803b"
                           "457003b8010000c8410000a040000080400000a042000000000000005c430000"
                           "964300803b457003b8010000c8410000a040000080400000a042000000000000"
                           "005c430000964300803b457003b8010000c8410000a0400000804000e0764500"
                           "50c3470000a0410000803f0000c8420000dc4200e076450050c3470000a04100"
                           "00803f0000c8420000c84358022c010000f04100007a440000a040cdcccc3dcd"
                           "cc4c3e6400760036c6";
    const BlobBytes blob = writeBlob(config, 1);
    char hex[2 * BLOB_SIZE + 1] = {};
    for (size_t i = 0; i < BLOB_SIZE; ++i) {
        std::snprintf(hex + 2 * i, 3, "%02x", static_cast<unsigned>(blob[i]));
    }
    TEST_ASSERT_EQUAL_STRING(expected, hex);
}

void test_a_flipped_bit_in_any_byte_is_a_crc_failure()
{
    const BlobBytes good = writeBlob(sample(3.0F), 9);
    MachineConfig out = {};
    uint32_t sequence = 0;
    // From the sequence on: the bytes before it have checks of their own.
    for (size_t i = 8; i < BLOB_SIZE; ++i) {
        BlobBytes bad = good;
        bad[i] ^= 0x01U;
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(st(Status::BlobCrc), st(readBlob(bad, out, sequence)),
                                        "a byte went unnoticed");
    }
}

void test_the_newer_valid_copy_is_chosen_even_across_a_sequence_wrap()
{
    const MachineConfig old_cfg = sample(1.0F);
    const MachineConfig new_cfg = sample(50.0F);
    MachineConfig out = {};
    uint32_t sequence = 0;
    int which = -1;

    TEST_ASSERT_EQUAL_UINT8(
        st(Status::Ok),
        st(chooseCopy(writeBlob(old_cfg, 5), writeBlob(new_cfg, 6), out, sequence, which)));
    TEST_ASSERT_EQUAL_INT(1, which);
    TEST_ASSERT_TRUE(sameFields(new_cfg, out));

    TEST_ASSERT_EQUAL_UINT8(
        st(Status::Ok),
        st(chooseCopy(writeBlob(new_cfg, 6), writeBlob(old_cfg, 5), out, sequence, which)));
    TEST_ASSERT_EQUAL_INT(0, which);

    // 0xFFFFFFFF then 0: the second is the newer.
    TEST_ASSERT_EQUAL_UINT8(st(Status::Ok),
                            st(chooseCopy(writeBlob(old_cfg, 0xFFFF'FFFFU), writeBlob(new_cfg, 0),
                                          out, sequence, which)));
    TEST_ASSERT_EQUAL_INT(1, which);
    TEST_ASSERT_EQUAL_UINT32(0, sequence);
}

void test_a_damaged_copy_leaves_the_other_and_two_damaged_is_a_status()
{
    const BlobBytes good = writeBlob(sample(1.0F), 5);
    BlobBytes bad = writeBlob(sample(50.0F), 6);
    bad[40] ^= 0x10U;
    MachineConfig out = {};
    uint32_t sequence = 0;
    int which = -1;

    TEST_ASSERT_EQUAL_UINT8(st(Status::Ok), st(chooseCopy(good, bad, out, sequence, which)));
    TEST_ASSERT_EQUAL_INT(0, which);
    TEST_ASSERT_EQUAL_UINT8(st(Status::Ok), st(chooseCopy(bad, good, out, sequence, which)));
    TEST_ASSERT_EQUAL_INT(1, which);

    const BlobBytes erased = [] {
        BlobBytes b;
        b.fill(0xFF); // erased flash
        return b;
    }();
    TEST_ASSERT_EQUAL_UINT8(st(Status::NoValidCopy),
                            st(chooseCopy(erased, bad, out, sequence, which)));
}

void test_a_copy_of_another_format_is_reported_and_an_older_valid_one_is_used()
{
    BlobBytes newer_firmware = writeBlob(sample(50.0F), 6);
    newer_firmware[4] = FORMAT_VERSION + 1;
    reseal(newer_firmware);
    const BlobBytes erased = [] {
        BlobBytes b;
        b.fill(0xFF);
        return b;
    }();
    MachineConfig out = {};
    uint32_t sequence = 0;
    int which = -1;

    TEST_ASSERT_EQUAL_UINT8(st(Status::BlobVersion),
                            st(chooseCopy(newer_firmware, erased, out, sequence, which)));
    // After a rollback of the firmware the copy of the older format is the one that can be read.
    TEST_ASSERT_EQUAL_UINT8(
        st(Status::Ok),
        st(chooseCopy(newer_firmware, writeBlob(sample(1.0F), 5), out, sequence, which)));
    TEST_ASSERT_EQUAL_INT(1, which);
}

void test_a_power_cut_at_every_byte_of_a_write_leaves_a_whole_configuration()
{
    const MachineConfig cfg_a = sample(1.0F);    // copy A, sequence 5, in use
    const MachineConfig cfg_old = sample(20.0F); // copy B, sequence 4, stale
    const MachineConfig cfg_new = sample(90.0F); // the write: sequence 6 into B
    const BlobBytes a = writeBlob(cfg_a, 5);
    const BlobBytes stale = writeBlob(cfg_old, 4);
    const BlobBytes fresh = writeBlob(cfg_new, 6);

    for (size_t cut = 0; cut <= BLOB_SIZE; ++cut) {
        // The first `cut` bytes of the new blob landed; the rest of the copy is as it was.
        BlobBytes b = stale;
        std::memcpy(b.data(), fresh.data(), cut);
        MachineConfig out = {};
        uint32_t sequence = 0;
        int which = -1;
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(st(Status::Ok), st(chooseCopy(a, b, out, sequence, which)),
                                        "no whole copy after a cut");
        const bool is_a = sameFields(cfg_a, out);
        const bool is_new = sameFields(cfg_new, out);
        TEST_ASSERT_TRUE_MESSAGE(is_a || is_new, "neither the old nor the new configuration");
        // Only a complete write may win over copy A.
        TEST_ASSERT_EQUAL_MESSAGE(cut == BLOB_SIZE, is_new, "a partial write was taken");
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_crc32_matches_the_standard_check_value);
    RUN_TEST(test_the_encoder_writes_exactly_the_payload_size);
    RUN_TEST(test_a_configuration_round_trips_through_its_stored_form);
    RUN_TEST(test_each_kind_of_damage_has_its_own_status);
    RUN_TEST(test_the_blob_is_the_one_the_script_writes);
    RUN_TEST(test_a_flipped_bit_in_any_byte_is_a_crc_failure);
    RUN_TEST(test_the_newer_valid_copy_is_chosen_even_across_a_sequence_wrap);
    RUN_TEST(test_a_damaged_copy_leaves_the_other_and_two_damaged_is_a_status);
    RUN_TEST(test_a_copy_of_another_format_is_reported_and_an_older_valid_one_is_used);
    RUN_TEST(test_a_power_cut_at_every_byte_of_a_write_leaves_a_whole_configuration);
    return UNITY_END();
}
