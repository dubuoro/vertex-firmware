// Host test of the assertion macros (conventions §4, #69). The handler is the target's hook
// (vertex_assert_failed); here it records the call and longjmps out, standing in for "halt".
#include <csetjmp>
#include <unity.h>

#include "vertex/core/assertion.hpp"

namespace
{
std::jmp_buf g_escape;
int g_calls = 0;
uint32_t g_id = 0;
uint32_t g_line = 0;
} // namespace

extern "C" [[noreturn]] void vertex_assert_failed(uint32_t id, const char*, uint32_t line)
{
    ++g_calls;
    g_id = id;
    g_line = line;
    std::longjmp(g_escape, 1);
}

void setUp()
{
    g_calls = 0;
    g_id = 0;
    g_line = 0;
}
void tearDown() {}

namespace
{

// True when the statement reached the handler.
template <typename F>
bool trips(F f)
{
    if (setjmp(g_escape) == 0) {
        f();
        return false;
    }
    return true;
}

} // namespace

void test_always_assert_passes_silently()
{
    TEST_ASSERT_FALSE(trips([] { VERTEX_ALWAYS_ASSERT(1 + 1 == 2); }));
    TEST_ASSERT_EQUAL_INT(0, g_calls);
}

void test_always_assert_trips_with_its_line()
{
    TEST_ASSERT_TRUE(trips([] { VERTEX_ALWAYS_ASSERT(1 + 1 == 3); }));
    TEST_ASSERT_EQUAL_INT(1, g_calls);
    TEST_ASSERT_NOT_EQUAL(0, g_line);
}

void test_ids_differ_per_call_site()
{
    trips([] { VERTEX_ALWAYS_ASSERT(false); });
    const uint32_t first = g_id;
    trips([] { VERTEX_ALWAYS_ASSERT(false); });
    TEST_ASSERT_NOT_EQUAL(first, g_id);
}

void test_condition_is_evaluated_once()
{
    int evaluations = 0;
    trips([&] { VERTEX_ALWAYS_ASSERT(++evaluations > 0); });
    TEST_ASSERT_EQUAL_INT(1, evaluations);
}

void test_id_is_a_compile_time_constant()
{
    static_assert(vertex::core::assertId("a.cpp", 10) != vertex::core::assertId("a.cpp", 11), "");
    static_assert(vertex::core::assertId("a.cpp", 10) != vertex::core::assertId("b.cpp", 10), "");
    TEST_PASS();
}

void test_assert_follows_the_build_type()
{
    const bool tripped = trips([] { VERTEX_ASSERT(false); });
#ifdef NDEBUG
    TEST_ASSERT_FALSE(tripped);
#else
    TEST_ASSERT_TRUE(tripped);
#endif
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_always_assert_passes_silently);
    RUN_TEST(test_always_assert_trips_with_its_line);
    RUN_TEST(test_ids_differ_per_call_site);
    RUN_TEST(test_condition_is_evaluated_once);
    RUN_TEST(test_id_is_a_compile_time_constant);
    RUN_TEST(test_assert_follows_the_build_type);
    return UNITY_END();
}
