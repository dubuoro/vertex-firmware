// The bounded JSON of the web layer: what does not fit or is not JSON is refused (#182).
#include <cstring>
#include <unity.h>

#include "vertex/web/Json.hpp"

using vertex::web::Reader;
using vertex::web::Writer;

void setUp() {}
void tearDown() {}

namespace
{

bool parse(Reader& reader, const char* text)
{
    return reader.parse(text, std::strlen(text));
}

void test_members_strings_and_arrays_are_found()
{
    Reader r;
    TEST_ASSERT_TRUE(parse(r, "{\"a\":{\"b\":1},\"method\":\"x\",\"l\":[{\"b\":2},3]}"));
    TEST_ASSERT_TRUE(r.isObject(r.root()));
    TEST_ASSERT_TRUE(r.equals(r.member(r.root(), "method"), "x"));
    TEST_ASSERT_EQUAL(-1, r.member(r.root(), "b")); // only direct members
    const int list = r.member(r.root(), "l");
    TEST_ASSERT_TRUE(r.isArray(list));
    TEST_ASSERT_EQUAL(2, r.size(list));
    TEST_ASSERT_TRUE(r.isObject(r.element(list, 0)));
    TEST_ASSERT_EQUAL(-1, r.element(list, 2));
}

void test_a_string_is_unescaped_into_its_buffer()
{
    Reader r;
    TEST_ASSERT_TRUE(parse(r, "{\"s\":\"a\\nb\\\"c\\\\d\\u0041\",\"z\":\"\\u0000\"}"));
    char out[16];
    TEST_ASSERT_TRUE(r.string(r.member(r.root(), "s"), out, sizeof out));
    TEST_ASSERT_EQUAL_STRING("a\nb\"c\\dA", out);
    TEST_ASSERT_FALSE(r.string(r.member(r.root(), "s"), out, 4)); // does not fit
    TEST_ASSERT_FALSE(r.string(r.member(r.root(), "z"), out, sizeof out));
    TEST_ASSERT_FALSE(r.string(-1, out, sizeof out));
}

void test_what_is_not_one_whole_value_is_refused()
{
    Reader r;
    TEST_ASSERT_FALSE(parse(r, ""));
    TEST_ASSERT_FALSE(parse(r, "{\"a\":"));
    TEST_ASSERT_FALSE(parse(r, "{\"a\":1]"));
    TEST_ASSERT_FALSE(parse(r, "{} {}"));
    TEST_ASSERT_FALSE(parse(r, "garbage"));
}

void test_more_values_than_tokens_are_refused()
{
    static char text[2 * Reader::TOKENS + 8];
    size_t n = 0;
    text[n++] = '[';
    for (size_t i = 0; i < Reader::TOKENS; ++i) {
        text[n++] = '[';
    }
    for (size_t i = 0; i < Reader::TOKENS; ++i) {
        text[n++] = ']';
    }
    text[n++] = ']';
    Reader r;
    TEST_ASSERT_FALSE(r.parse(text, n));
}

void test_the_writer_escapes_and_writes_fixed_point()
{
    char buffer[64];
    Writer w(buffer, sizeof buffer);
    w.text("a\"b\\c\nd\x01");
    w.raw(",");
    w.number(-1.5F);
    w.raw(",");
    w.number(220.0F);
    w.raw(",");
    w.integer(7);
    TEST_ASSERT_TRUE(w.ok());
    TEST_ASSERT_EQUAL_STRING("\"a\\\"b\\\\c\\nd \",-1.500,220.000,7", w.data());
}

void test_the_writer_reports_what_did_not_fit_and_stays_inside()
{
    char buffer[9] = {0, 0, 0, 0, 0, 0, 0, 0, 'x'};
    Writer w(buffer, 8);
    w.raw("123456789");
    TEST_ASSERT_FALSE(w.ok());
    TEST_ASSERT_EQUAL_CHAR('x', buffer[8]);
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_members_strings_and_arrays_are_found);
    RUN_TEST(test_a_string_is_unescaped_into_its_buffer);
    RUN_TEST(test_what_is_not_one_whole_value_is_refused);
    RUN_TEST(test_more_values_than_tokens_are_refused);
    RUN_TEST(test_the_writer_escapes_and_writes_fixed_point);
    RUN_TEST(test_the_writer_reports_what_did_not_fit_and_stays_inside);
    return UNITY_END();
}
