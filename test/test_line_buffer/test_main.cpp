#include <unity.h>

#include "vertex/core/LineBuffer.hpp"

using vertex::core::LineBuffer;

namespace
{

// Feeds the text and returns how many lines came out; `out` holds the last one.
template <size_t N>
int feed(LineBuffer<N>& buffer, const char* text, char* out, size_t capacity)
{
    int lines = 0;
    for (; *text != '\0'; ++text) {
        lines += buffer.push(*text, out, capacity) ? 1 : 0;
    }
    return lines;
}

void a_line_comes_out_without_its_terminator()
{
    LineBuffer<16> buffer;
    char out[16] = {};
    TEST_ASSERT_EQUAL(0, feed(buffer, "G0 X1", out, sizeof out));
    TEST_ASSERT_EQUAL(1, feed(buffer, "\n", out, sizeof out));
    TEST_ASSERT_EQUAL_STRING("G0 X1", out);
}

void cr_lf_and_empty_lines_give_nothing_extra()
{
    LineBuffer<16> buffer;
    char out[16] = {};
    TEST_ASSERT_EQUAL(2, feed(buffer, "\r\n\nM112\r\nG1\r", out, sizeof out));
    TEST_ASSERT_EQUAL_STRING("G1", out);
}

void a_line_beyond_the_capacity_is_discarded_whole()
{
    LineBuffer<16> buffer;
    char out[4] = {};
    TEST_ASSERT_EQUAL(0, feed(buffer, "abcd\n", out, sizeof out));
    TEST_ASSERT_EQUAL(1, feed(buffer, "abc\n", out, sizeof out));
    TEST_ASSERT_EQUAL_STRING("abc", out);
}

void a_line_beyond_the_buffer_leaves_no_tail_behind()
{
    LineBuffer<4> buffer;
    char out[16] = {};
    TEST_ASSERT_EQUAL(0, feed(buffer, "G1 X100\n", out, sizeof out));
    TEST_ASSERT_EQUAL(1, feed(buffer, "M112\n", out, sizeof out));
    TEST_ASSERT_EQUAL_STRING("M112", out);
}

void a_line_with_a_nul_is_discarded_and_not_cut_short()
{
    LineBuffer<16> buffer;
    char out[16] = {};
    const char bytes[] = {'G', '1', '\0', 'X', '\n'};
    for (const char c : bytes) {
        TEST_ASSERT_FALSE(buffer.push(c, out, sizeof out));
    }
}

} // namespace

void setUp() {}
void tearDown() {}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(a_line_comes_out_without_its_terminator);
    RUN_TEST(cr_lf_and_empty_lines_give_nothing_extra);
    RUN_TEST(a_line_beyond_the_capacity_is_discarded_whole);
    RUN_TEST(a_line_beyond_the_buffer_leaves_no_tail_behind);
    RUN_TEST(a_line_with_a_nul_is_discarded_and_not_cut_short);
    return UNITY_END();
}
