#include <cstring>
#include <string>
#include <unity.h>

#include "vertex/web/Settings.hpp"

using vertex::web::Settings;

void setUp() {}
void tearDown() {}

namespace
{

struct Rig
{
    char document[128] = {};
    char answer[256] = {};
    Settings settings{document, sizeof document, answer, sizeof answer};

    bool set(const char* key, const char* value)
    {
        return settings.set(key, value, std::strlen(value));
    }
    std::string at(const char* key)
    {
        size_t length = 0;
        const char* text = settings.find(key, length);
        return text == nullptr ? "(none)" : std::string(text, length);
    }
    void load(const char* text) { settings.load(text, std::strlen(text)); }
};

void is(const char* expected, const std::string& actual)
{
    TEST_ASSERT_EQUAL_STRING(expected, actual.c_str());
}

void test_it_starts_as_an_empty_object()
{
    Rig rig;
    is("{}", rig.at(""));
    is("(none)", rig.at("general"));
}

void test_a_dotted_key_makes_the_objects_on_the_way()
{
    Rig rig;
    TEST_ASSERT_TRUE(rig.set("dashboard.one", "[1,2]"));
    TEST_ASSERT_TRUE(rig.set("general.name", "\"a}b\""));
    TEST_ASSERT_TRUE(rig.set("dashboard.two", "[]"));
    is("{\"dashboard\":{\"one\":[1,2],\"two\":[]},\"general\":{\"name\":\"a}b\"}}", rig.at(""));
    is("[1,2]", rig.at("dashboard.one"));
    is("\"a}b\"", rig.at("general.name"));
}

void test_a_value_is_replaced_whatever_it_was()
{
    Rig rig;
    TEST_ASSERT_TRUE(rig.set("a.b", "1"));
    TEST_ASSERT_TRUE(rig.set("a.b", "[{\"c\":\"]\"}]"));
    is("{\"a\":{\"b\":[{\"c\":\"]\"}]}}", rig.at(""));
    TEST_ASSERT_TRUE(rig.set("a", "2"));
    TEST_ASSERT_TRUE(rig.set("a.d", "3"));
    is("{\"a\":{\"d\":3}}", rig.at(""));
}

void test_a_key_is_removed_with_its_comma()
{
    Rig rig;
    rig.load("{\"a\":1,\"b\":{\"c\":2},\"d\":3}");
    TEST_ASSERT_TRUE(rig.settings.remove("b.c"));
    is("{\"a\":1,\"b\":{},\"d\":3}", rig.at(""));
    TEST_ASSERT_TRUE(rig.settings.remove("a"));
    TEST_ASSERT_TRUE(rig.settings.remove("d"));
    is("{\"b\":{}}", rig.at(""));
    TEST_ASSERT_FALSE(rig.settings.remove("d"));
    TEST_ASSERT_TRUE(rig.settings.remove("b"));
    is("{}", rig.at(""));
}

void test_what_does_not_fit_changes_nothing()
{
    Rig rig;
    TEST_ASSERT_TRUE(rig.set("a", "1"));
    const std::string large = "\"" + std::string(sizeof rig.document, 'x') + "\"";
    TEST_ASSERT_FALSE(rig.set("b", large.c_str()));
    TEST_ASSERT_FALSE(rig.set("a", large.c_str()));
    is("{\"a\":1}", rig.at(""));
}

void test_a_bad_key_is_refused()
{
    Rig rig;
    const std::string longer(Settings::KEY, 'k');
    TEST_ASSERT_FALSE(rig.set("", "1"));
    TEST_ASSERT_FALSE(rig.set("a..b", "1"));
    TEST_ASSERT_FALSE(rig.set("a.", "1"));
    TEST_ASSERT_FALSE(rig.set("a\"b", "1"));
    TEST_ASSERT_FALSE(rig.set(longer.c_str(), "1"));
    is("{}", rig.at(""));
}

// jsmn takes brackets and quotes inside a primitive: kept, they would open the document.
void test_a_value_that_does_not_end_is_refused()
{
    const char* const broken[] = {"1{", "1{}", "1\"", "tx]", "1,2", "[1{]", "{}}", "\"a", "\"a\"b"};
    for (const char* text : broken) {
        Rig rig;
        TEST_ASSERT_FALSE_MESSAGE(rig.set("a", text), text);
        TEST_ASSERT_TRUE(rig.set("b", "-1.5e+3"));
        is("{\"b\":-1.5e+3}", rig.at(""));
    }
}

void test_a_stored_text_that_is_not_one_object_is_empty()
{
    const char* const broken[] = {"",    "{\"a\":1", "{\"a\":\"x}", "[1]",
                                  "{}x", "{\"a\"1}", "{\"a\":}",    "{\"a\":[}"};
    for (const char* text : broken) {
        Rig rig;
        rig.load("{\"old\":1}");
        rig.load(text);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("{}", rig.at("").c_str(), text);
    }
    Rig rig;
    rig.load("{ \"a\" : 1 }\n");
    is("1", rig.at("a"));
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_it_starts_as_an_empty_object);
    RUN_TEST(test_a_dotted_key_makes_the_objects_on_the_way);
    RUN_TEST(test_a_value_is_replaced_whatever_it_was);
    RUN_TEST(test_a_key_is_removed_with_its_comma);
    RUN_TEST(test_what_does_not_fit_changes_nothing);
    RUN_TEST(test_a_bad_key_is_refused);
    RUN_TEST(test_a_value_that_does_not_end_is_refused);
    RUN_TEST(test_a_stored_text_that_is_not_one_object_is_empty);
    return UNITY_END();
}
