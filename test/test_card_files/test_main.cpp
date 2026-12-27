// The listing and the new folders of the card, as Mainsail asks for them (#293).
#include <cstdio>
#include <cstring>
#include <string>
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/web/CardFiles.hpp"
#include "vertex/web/Json.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

#define ASSERT_HOLDS(text, part) TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, part), text)

struct Rig
{
    void call(web::FileCall::Kind kind, const char* path, bool job = false)
    {
        web::FileCall file{};
        file.kind = kind;
        std::snprintf(file.id, sizeof file.id, "7");
        std::snprintf(file.path, sizeof file.path, "%s", path);
        web::runFileCall(card, file, job, reply, sizeof reply, notice, sizeof notice);
        web::Reader reader;
        if (std::strlen(reply) < 1000) {
            TEST_ASSERT_TRUE_MESSAGE(reader.parse(reply, std::strlen(reply)), reply);
        }
    }
    void list(const char* path) { call(web::FileCall::Kind::List, path); }

    host::FakeCardStore card;
    char reply[32768] = {};
    char notice[512] = {};
};

void test_a_folder_is_listed_without_its_hidden_names()
{
    Rig rig;
    rig.card.files["a.gcode"] = "1234";
    rig.card.files[".upload.part"] = "x";
    rig.card.folders.insert("sub");
    rig.card.files["sub/b.gcode"] = "12";
    rig.list("gcodes");
    ASSERT_HOLDS(rig.reply, "\"id\":7,\"result\":{\"dirs\":[{\"dirname\":\"sub\",");
    ASSERT_HOLDS(rig.reply, "\"files\":[{\"filename\":\"a.gcode\",\"modified\":0,\"size\":4,"
                            "\"permissions\":\"rw\"}]");
    ASSERT_HOLDS(rig.reply, "\"root_info\":{\"name\":\"gcodes\",\"permissions\":\"rw\"}");
    TEST_ASSERT_NULL(std::strstr(rig.reply, ".upload"));
    TEST_ASSERT_NULL(std::strstr(rig.reply, "b.gcode"));
    TEST_ASSERT_EQUAL_STRING("", rig.notice);
    rig.list("gcodes/sub");
    ASSERT_HOLDS(rig.reply, "\"filename\":\"b.gcode\"");
}

void test_the_space_of_a_large_card_does_not_wrap()
{
    Rig rig;
    rig.card.total = 32'000'000'000ULL;
    rig.card.free = 31'000'000'000ULL;
    rig.list("gcodes");
    ASSERT_HOLDS(rig.reply, "\"disk_usage\":{\"total\":32000000000,\"used\":1000000000,"
                            "\"free\":31000000000}");
}

void test_a_folder_of_100_is_listed_whole_and_one_too_large_is_an_error()
{
    Rig rig;
    for (int i = 0; i < 100; ++i) {
        rig.card.files[std::string(87, 'n') + std::to_string(100 + i)] = "";
    }
    rig.list("gcodes");
    ASSERT_HOLDS(rig.reply, "n100\"");
    ASSERT_HOLDS(rig.reply, "n199\"");
    for (int i = 100; i < 300; ++i) {
        rig.card.files[std::string(87, 'm') + std::to_string(100 + i)] = "";
    }
    rig.list("gcodes");
    ASSERT_HOLDS(rig.reply, "\"error\":{\"code\":400,\"message\":\"folder too large\"}");
}

void test_a_path_outside_the_root_is_refused()
{
    Rig rig;
    for (const char* bad : {"gcodes/../x", "other", "gcodesx", "gcodes/none"}) {
        rig.list(bad);
        ASSERT_HOLDS(rig.reply, "\"error\":{");
    }
}

void test_a_folder_is_made_and_told()
{
    Rig rig;
    rig.call(web::FileCall::Kind::MakeDir, "gcodes/new");
    TEST_ASSERT_EQUAL(1, rig.card.folders.count("new"));
    ASSERT_HOLDS(rig.reply, "\"item\":{\"path\":\"new\",\"root\":\"gcodes\"");
    ASSERT_HOLDS(rig.reply, "\"action\":\"create_dir\"");
    ASSERT_HOLDS(rig.notice, "\"method\":\"notify_filelist_changed\",\"params\":[{");
    ASSERT_HOLDS(rig.notice, "\"action\":\"create_dir\"");
    for (const char* bad :
         {"gcodes", "gcodes/new", "gcodes/a/../b", "gcodes/.x", "gcodes/new/.x"}) {
        rig.call(web::FileCall::Kind::MakeDir, bad);
        ASSERT_HOLDS(rig.reply, "\"error\":{");
        TEST_ASSERT_EQUAL_STRING("", rig.notice);
    }
}

void test_no_folder_is_made_during_a_job()
{
    Rig rig;
    rig.call(web::FileCall::Kind::MakeDir, "gcodes/new", true);
    ASSERT_HOLDS(rig.reply, "\"error\":{\"code\":403");
    TEST_ASSERT_EQUAL(0, rig.card.folders.count("new"));
    rig.call(web::FileCall::Kind::List, "gcodes", true);
    ASSERT_HOLDS(rig.reply, "\"result\":");
}

} // namespace

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_folder_is_listed_without_its_hidden_names);
    RUN_TEST(test_the_space_of_a_large_card_does_not_wrap);
    RUN_TEST(test_a_folder_of_100_is_listed_whole_and_one_too_large_is_an_error);
    RUN_TEST(test_a_path_outside_the_root_is_refused);
    RUN_TEST(test_a_folder_is_made_and_told);
    RUN_TEST(test_no_folder_is_made_during_a_job);
    return UNITY_END();
}
