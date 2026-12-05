#include <unity.h>

#include "vertex/core/FlashInterlock.hpp"
#include "vertex/storage/FlashGate.hpp"

using vertex::core::FlashInterlock;
using vertex::core::Status;
using vertex::storage::FlashGate;

namespace
{

struct FakeFlash final : vertex::hal::IFlash
{
    Status erase(uint32_t) override
    {
        ++erases;
        return Status::Ok;
    }
    Status write(uint32_t, const uint8_t*, size_t) override
    {
        ++writes;
        return Status::Ok;
    }
    int erases = 0;
    int writes = 0;
};

} // namespace

void test_motion_and_flash_exclude_each_other_and_flash_claims_nest()
{
    FlashInterlock lock;
    TEST_ASSERT_EQUAL(Status::Ok, lock.claimFlash());
    TEST_ASSERT_EQUAL(Status::Ok, lock.claimFlash());
    TEST_ASSERT_EQUAL(Status::Rejected, lock.claimMotion());
    lock.releaseFlash();
    TEST_ASSERT_EQUAL(Status::Rejected, lock.claimMotion());
    lock.releaseFlash();
    TEST_ASSERT_EQUAL(Status::Ok, lock.claimMotion());
    TEST_ASSERT_EQUAL(Status::Rejected, lock.claimFlash());
    TEST_ASSERT_EQUAL(Status::Rejected, lock.claimMotion());
    lock.releaseMotion();
    TEST_ASSERT_EQUAL(Status::Ok, lock.claimFlash());
}

void test_the_gate_refuses_during_motion_and_works_after()
{
    FakeFlash flash;
    FlashInterlock lock;
    FlashGate gate(flash, lock);
    const uint8_t data[4] = {1, 2, 3, 4};
    TEST_ASSERT_EQUAL(Status::Ok, gate.write(0, data, sizeof data));
    TEST_ASSERT_EQUAL(Status::Ok, lock.claimMotion());
    TEST_ASSERT_EQUAL(Status::Rejected, gate.erase(0));
    TEST_ASSERT_EQUAL(Status::Rejected, gate.write(0, data, sizeof data));
    TEST_ASSERT_EQUAL(1, flash.writes);
    TEST_ASSERT_EQUAL(0, flash.erases);
    lock.releaseMotion();
    TEST_ASSERT_EQUAL(Status::Ok, gate.erase(0));
    TEST_ASSERT_EQUAL(1, flash.erases);
    // The gate releases its claim, so motion can start again.
    TEST_ASSERT_EQUAL(Status::Ok, lock.claimMotion());
}

void test_the_gate_refuses_a_write_longer_than_a_sector()
{
    FakeFlash flash;
    FlashInterlock lock;
    FlashGate gate(flash, lock);
    static uint8_t big[vertex::hal::FLASH_SECTOR_BYTES + 1];
    TEST_ASSERT_EQUAL(Status::Rejected, gate.write(0, big, sizeof big));
    TEST_ASSERT_EQUAL(0, flash.writes);
}

void setUp() {}
void tearDown() {}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_motion_and_flash_exclude_each_other_and_flash_claims_nest);
    RUN_TEST(test_the_gate_refuses_during_motion_and_works_after);
    RUN_TEST(test_the_gate_refuses_a_write_longer_than_a_sector);
    return UNITY_END();
}
