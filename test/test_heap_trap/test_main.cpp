// Self-test of the host heap trap (#36, rule 5): an allocation counts only while it is armed.
#include <unity.h>

#include "../heap_trap.hpp"

void setUp()
{
    heap_trap::reset();
}
void tearDown()
{
    heap_trap::reset();
}

void test_allocation_before_arming_is_free()
{
    int* p = new int(1);
    delete p;
    TEST_ASSERT_EQUAL_UINT32(0, heap_trap::violations());
}

void test_new_after_arming_is_counted()
{
    heap_trap::arm();
    int* volatile p = new int(1); // volatile: the optimiser may drop an unused new/delete pair
    heap_trap::disarm();
    delete p;
    TEST_ASSERT_EQUAL_UINT32(1, heap_trap::violations());
}

void test_array_new_after_arming_is_counted()
{
    heap_trap::arm();
    char* volatile p = new char[16];
    heap_trap::disarm();
    delete[] p;
    TEST_ASSERT_EQUAL_UINT32(1, heap_trap::violations());
}

void test_code_that_does_not_allocate_stays_clean()
{
    heap_trap::arm();
    volatile int sum = 0;
    for (int i = 0; i < 100; ++i) {
        sum = sum + i;
    }
    heap_trap::disarm();
    TEST_ASSERT_EQUAL_UINT32(0, heap_trap::violations());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_allocation_before_arming_is_free);
    RUN_TEST(test_new_after_arming_is_counted);
    RUN_TEST(test_array_new_after_arming_is_counted);
    RUN_TEST(test_code_that_does_not_allocate_stays_clean);
    return UNITY_END();
}
