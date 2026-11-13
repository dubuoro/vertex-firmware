// Throwaway: proves the sanitizers fail a test. Must not be merged.
#include <unity.h>

void setUp() {}
void tearDown() {}

static void test_out_of_bounds_write() {
    volatile int buffer[4] = {0, 0, 0, 0};
    volatile int index = 4;
    buffer[index] = 1;  // one past the end: ASan must abort
    TEST_ASSERT_EQUAL(0, buffer[0]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_out_of_bounds_write);
    return UNITY_END();
}
