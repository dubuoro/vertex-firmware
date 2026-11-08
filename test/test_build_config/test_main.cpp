// Proves the build applies the language subset of conventions section 2 to code under test.
// A flag that stops reaching the compiler fails here, not on a review.
#include <unity.h>

void setUp() {}
void tearDown() {}

void test_language_is_cxx17()
{
    TEST_ASSERT_EQUAL_INT64(201703L, static_cast<long long>(__cplusplus));
}

void test_exceptions_are_off()
{
#ifdef __cpp_exceptions
    TEST_FAIL_MESSAGE("exceptions are enabled");
#endif
}

void test_rtti_is_off()
{
#ifdef __cpp_rtti
    TEST_FAIL_MESSAGE("RTTI is enabled");
#endif
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_language_is_cxx17);
    RUN_TEST(test_exceptions_are_off);
    RUN_TEST(test_rtti_is_off);
    return UNITY_END();
}
