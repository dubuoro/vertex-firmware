#include <unity.h>

#include "vertex/core/LineBuffer.hpp"

using vertex::core::Line;
using vertex::core::LineBuffer;

namespace
{

// Feeds the text and returns how many lines came out; `out` holds the last one.
template <size_t N>
int feed(LineBuffer<N>& buffer, const char* text, char* out, size_t capacity)
{
    int lines = 0;
    for (; *text != '\0'; ++text) {
        lines += buffer.push(*text, out, capacity) == Line::Ready ? 1 : 0;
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
        TEST_ASSERT_TRUE(buffer.push(c, out, sizeof out) == Line::None);
    }
}

// Feeds the text and returns what its last character gave.
template <size_t N>
Line last(LineBuffer<N>& buffer, const char* text, char* out, size_t capacity)
{
    Line line = Line::None;
    for (; *text != '\0'; ++text) {
        line = buffer.push(*text, out, capacity);
    }
    return line;
}

void a_line_too_long_is_said_once_and_the_next_one_is_read()
{
    LineBuffer<16> buffer;
    char out[8] = {};
    TEST_ASSERT_TRUE(last(buffer, "G1 X1000\n", out, sizeof out) == Line::TooLong);
    TEST_ASSERT_TRUE(last(buffer, "\n", out, sizeof out) == Line::None);
    TEST_ASSERT_TRUE(last(buffer, "M112\n", out, sizeof out) == Line::Ready);
}

void a_comment_beyond_the_limit_is_cut()
{
    LineBuffer<16> buffer;
    char out[8] = {};
    TEST_ASSERT_TRUE(last(buffer, "M105 ;long\n", out, sizeof out) == Line::Ready);
    TEST_ASSERT_EQUAL_STRING("M105 ;l", out);
    // The comment starts past the limit, after blanks.
    TEST_ASSERT_TRUE(last(buffer, "G1 X100  ;long\n", out, sizeof out) == Line::Ready);
    TEST_ASSERT_EQUAL_STRING("G1 X100", out);
    // A blank past the limit does not hide the word that follows it.
    TEST_ASSERT_TRUE(last(buffer, "G1 X100 Y1 ;\n", out, sizeof out) == Line::TooLong);
}

// `SDCARD_PRINT_FILE FILENAME=a;b.gcode` cut at its `;` would print another file.
void a_semicolon_inside_a_word_does_not_start_a_comment()
{
    LineBuffer<16> buffer;
    char out[8] = {};
    TEST_ASSERT_TRUE(last(buffer, "F=aaaaa;v2\n", out, sizeof out) == Line::TooLong);
    TEST_ASSERT_TRUE(last(buffer, "F=a;aaaaaa\n", out, sizeof out) == Line::TooLong);
    TEST_ASSERT_TRUE(last(buffer, ";comment only\n", out, sizeof out) == Line::Ready);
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
    RUN_TEST(a_line_too_long_is_said_once_and_the_next_one_is_read);
    RUN_TEST(a_comment_beyond_the_limit_is_cut);
    RUN_TEST(a_semicolon_inside_a_word_does_not_start_a_comment);
    return UNITY_END();
}
