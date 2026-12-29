// The listing and the changes of the card, as Mainsail asks for them (#293).
#include <atomic>
#include <cstdio>
#include <cstring>
#include <string>
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/web/CardFiles.hpp"
#include "vertex/web/Catalog.hpp"
#include "vertex/web/Json.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

#define ASSERT_HOLDS(text, part) TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, part), text)

struct Rig
{
    void call(web::FileCall::Kind kind, const char* path, bool active = false,
              const char* dest = "")
    {
        job = active;
        web::FileCall file{};
        file.kind = kind;
        std::snprintf(file.id, sizeof file.id, "7");
        std::snprintf(file.path, sizeof file.path, "%s", path);
        std::snprintf(file.dest, sizeof file.dest, "%s", dest);
        web::runFileCall(card, catalog, file, job, reply, sizeof reply, notice, sizeof notice);
        web::Reader reader;
        if (std::strlen(reply) < 1000) {
            TEST_ASSERT_TRUE_MESSAGE(reader.parse(reply, std::strlen(reply)), reply);
        }
    }
    void list(const char* path) { call(web::FileCall::Kind::List, path); }
    void move(const char* from, const char* to)
    {
        call(web::FileCall::Kind::Move, from, false, to);
    }
    // The call was refused, with nothing told to the clients.
    void refused(const char* code)
    {
        ASSERT_HOLDS(reply, (std::string("\"error\":{\"code\":") + code).c_str());
        TEST_ASSERT_EQUAL_STRING("", notice);
    }

    host::FakeCardStore card;
    web::Catalog catalog; // with no memory: test_metadata gives it some
    std::atomic<bool> job{false};
    char reply[32768] = {};
    char notice[512] = {};
};

void test_the_settings_are_saved_and_read_back()
{
    Rig rig;
    char stored[64] = {};
    TEST_ASSERT_EQUAL(0, web::readSettings(rig.card, stored, sizeof stored));
    web::FileCall save{};
    save.kind = web::FileCall::Kind::Save;
    save.data = "{\"a\":1}";
    save.length = 7;
    web::runFileCall(rig.card, rig.catalog, save, rig.job, rig.reply, sizeof rig.reply, rig.notice,
                     sizeof rig.notice);
    TEST_ASSERT_EQUAL_STRING("ok", rig.reply);
    TEST_ASSERT_EQUAL_STRING("", rig.notice);
    TEST_ASSERT_EQUAL(7, web::readSettings(rig.card, stored, sizeof stored));
    TEST_ASSERT_EQUAL_MEMORY("{\"a\":1}", stored, 7);
    TEST_ASSERT_EQUAL(0, web::readSettings(rig.card, stored, 6)); // larger than its place
    rig.card.fail_write = true;
    web::runFileCall(rig.card, rig.catalog, save, rig.job, rig.reply, sizeof rig.reply, rig.notice,
                     sizeof rig.notice);
    TEST_ASSERT_EQUAL_STRING("failed", rig.reply);
}

void test_settings_left_by_a_cut_save_are_read()
{
    Rig rig;
    rig.card.files[".mainsail.tmp"] = "{}";
    char stored[64] = {};
    TEST_ASSERT_EQUAL(2, web::readSettings(rig.card, stored, sizeof stored));
    // Under its name again: the next save starts by emptying the temporary one.
    TEST_ASSERT_EQUAL(1, rig.card.files.count(".mainsail.json"));
    TEST_ASSERT_EQUAL(0, rig.card.files.count(".mainsail.tmp"));
}

void fillFolder(host::FakeCardStore& card)
{
    card.folders = {"dir", "dir/deep", "dir/deep/er", "other"};
    card.files = {{"dir/.hidden", "x"},  {"dir/a", "x"}, {"dir/deep/b", "x"},
                  {"dir/deep/er/c", ""}, {"dir/z", "x"}, {"directory.gcode", "x"}};
}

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

// A card that was pulled must not look like an empty one.
void test_a_folder_that_fails_to_be_read_is_an_error()
{
    Rig rig;
    fillFolder(rig.card);
    for (const int read : {0, 2}) {
        rig.card.fail_after = read;
        rig.list("gcodes/dir");
        ASSERT_HOLDS(rig.reply, "\"error\":{\"code\":400,\"message\":\"folder not read\"}");
        rig.call(web::FileCall::Kind::DeleteDir, "gcodes/dir");
        ASSERT_HOLDS(rig.reply, "\"message\":\"folder not deleted\"");
    }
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
    rig.card.modified = 1798519650;
    rig.call(web::FileCall::Kind::MakeDir, "gcodes/new");
    TEST_ASSERT_EQUAL(1, rig.card.folders.count("new"));
    ASSERT_HOLDS(rig.reply, "\"item\":{\"path\":\"new\",\"root\":\"gcodes\"");
    ASSERT_HOLDS(rig.reply, "\"action\":\"create_dir\"");
    ASSERT_HOLDS(rig.notice, "\"method\":\"notify_filelist_changed\",\"params\":[{");
    ASSERT_HOLDS(rig.notice, "\"action\":\"create_dir\"");
    ASSERT_HOLDS(rig.reply, "\"modified\":1798519650");
    ASSERT_HOLDS(rig.notice, "\"modified\":1798519650");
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

void test_a_file_is_deleted_and_told()
{
    Rig rig;
    rig.card.files["a.gcode"] = "1234";
    rig.card.folders.insert("dir");
    rig.call(web::FileCall::Kind::DeleteFile, "gcodes/a.gcode");
    TEST_ASSERT_TRUE(rig.card.files.empty());
    ASSERT_HOLDS(rig.reply, "\"item\":{\"path\":\"a.gcode\",\"root\":\"gcodes\"");
    ASSERT_HOLDS(rig.reply, "\"action\":\"delete_file\"");
    ASSERT_HOLDS(rig.notice, "\"action\":\"delete_file\"");
    for (const char* bad : {"gcodes", "gcodes/", "gcodes/dir", "gcodes/none", "gcodes/dir/../dir",
                            "gcodes/.upload.part", "config/a"}) {
        rig.call(web::FileCall::Kind::DeleteFile, bad);
        rig.refused("400");
    }
    TEST_ASSERT_EQUAL(1, rig.card.folders.size());
}

void test_a_folder_is_deleted_with_what_it_holds()
{
    Rig rig;
    fillFolder(rig.card);
    rig.call(web::FileCall::Kind::DeleteDir, "gcodes/dir");
    ASSERT_HOLDS(rig.reply, "\"action\":\"delete_dir\"");
    ASSERT_HOLDS(rig.notice, "\"action\":\"delete_dir\"");
    TEST_ASSERT_EQUAL(1, rig.card.folders.size());
    TEST_ASSERT_EQUAL(1, rig.card.files.size());
    for (const char* bad : {"gcodes", "gcodes/", "gcodes/directory.gcode", "gcodes/none"}) {
        rig.call(web::FileCall::Kind::DeleteDir, bad);
        rig.refused("400");
    }
    TEST_ASSERT_EQUAL(1, rig.card.files.size());
}

// A PC writes names longer than the web can ask for: not listed, and no obstacle to a delete.
void test_a_long_name_does_not_keep_its_folder()
{
    Rig rig;
    const std::string longest(200, 'n');
    rig.card.folders.insert("dir");
    rig.card.files["dir/" + longest] = "x";
    rig.list("gcodes/dir");
    TEST_ASSERT_NULL(std::strstr(rig.reply, "nnn"));
    rig.call(web::FileCall::Kind::DeleteDir, "gcodes/dir");
    ASSERT_HOLDS(rig.reply, "\"action\":\"delete_dir\"");
    TEST_ASSERT_TRUE(rig.card.files.empty());
}

// The clients read again a folder of which a part is gone.
void test_a_delete_that_fails_midway_keeps_the_rest_and_is_told()
{
    Rig rig;
    fillFolder(rig.card);
    rig.card.stuck = "dir/deep/b";
    rig.call(web::FileCall::Kind::DeleteDir, "gcodes/dir");
    ASSERT_HOLDS(rig.reply, "\"error\":{\"code\":400");
    ASSERT_HOLDS(rig.notice, "\"item\":{\"path\":\"dir\"");
    ASSERT_HOLDS(rig.notice, "\"action\":\"create_dir\"");
    TEST_ASSERT_EQUAL(1, rig.card.files.count("dir/deep/b"));
}

void test_a_job_that_starts_stops_the_delete_of_a_folder()
{
    Rig rig;
    fillFolder(rig.card);
    rig.card.on_removed = [&rig] { rig.job = true; };
    rig.call(web::FileCall::Kind::DeleteDir, "gcodes/dir");
    ASSERT_HOLDS(rig.reply, "\"error\":{\"code\":403");
    TEST_ASSERT_EQUAL(5, rig.card.files.size());
}

void test_a_file_and_a_folder_are_moved_and_told()
{
    Rig rig;
    fillFolder(rig.card);
    rig.move("gcodes/dir/a", "gcodes/other/b c.gcode");
    TEST_ASSERT_EQUAL(1, rig.card.files.count("other/b c.gcode"));
    ASSERT_HOLDS(rig.reply, "\"item\":{\"path\":\"other/b c.gcode\",\"root\":\"gcodes\"");
    ASSERT_HOLDS(rig.reply, "\"size\":1");
    ASSERT_HOLDS(rig.reply, "\"source_item\":{\"path\":\"dir/a\",\"root\":\"gcodes\"}");
    ASSERT_HOLDS(rig.notice, "\"source_item\":{\"path\":\"dir/a\",\"root\":\"gcodes\"}");
    ASSERT_HOLDS(rig.notice, "\"action\":\"move_file\"");
    rig.move("gcodes/dir", "gcodes/other/dir");
    TEST_ASSERT_EQUAL(1, rig.card.files.count("other/dir/deep/b"));
    ASSERT_HOLDS(rig.notice, "\"action\":\"move_dir\"");
    // One name that starts as the other is not inside it.
    rig.move("gcodes/other", "gcodes/other2");
    ASSERT_HOLDS(rig.notice, "\"action\":\"move_dir\"");
}

void test_the_longest_paths_fit_the_notice()
{
    Rig rig;
    rig.card.files[std::string(95, 'a')] = "x";
    rig.move(("gcodes/" + std::string(95, 'a')).c_str(),
             ("gcodes/" + std::string(95, 'b')).c_str());
    web::Reader reader;
    TEST_ASSERT_TRUE_MESSAGE(reader.parse(rig.notice, std::strlen(rig.notice)), rig.notice);
}

void test_a_move_over_a_name_or_out_of_the_root_is_refused()
{
    Rig rig;
    fillFolder(rig.card);
    const auto files = rig.card.files;
    const char* const bad[][2] = {
        {"gcodes/dir/a", "gcodes/dir/z"},
        {"gcodes/dir/a", "gcodes/other"},
        {"gcodes/dir/a", "gcodes/../a"},
        {"gcodes/dir/a", "config/a"},
        {"gcodes/dir/a", "gcodes"},
        {"gcodes/dir/a", "gcodes/.a"},
        {"gcodes/dir/a", "gcodes/other/"},
        {"gcodes/none", "gcodes/b"},
        {"gcodes", "gcodes/b"},
        {"gcodes/dir/.hidden", "gcodes/b"},
        {"gcodes/dir/a", "gcodes/none/a"},
    };
    for (const auto& row : bad) {
        rig.move(row[0], row[1]);
        rig.refused("400");
    }
    TEST_ASSERT_TRUE(files == rig.card.files);
}

// FAT takes no notice of the case, of a point or space that ends a name, nor of a double slash.
void test_a_folder_does_not_go_into_itself()
{
    Rig rig;
    fillFolder(rig.card);
    rig.card.folders.insert({"DIR", "dir.", "dir ", "dir/"});
    for (const char* bad : {"gcodes/dir/deep/x", "gcodes/dir/x", "gcodes/DIR/x", "gcodes/dir./x",
                            "gcodes/dir /x", "gcodes/dir//x"}) {
        rig.move("gcodes/dir", bad);
        rig.refused("400");
    }
    rig.move("gcodes//dir", "gcodes/dir/x");
    rig.refused("400");
    // "peças" and "PEÇAS".
    rig.card.folders.insert({"pe\xC3\xA7"
                             "as",
                             "PE\xC3\x87"
                             "AS"});
    rig.move("gcodes/pe\xC3\xA7"
             "as",
             "gcodes/PE\xC3\x87"
             "AS/x");
    rig.refused("400");
}

void test_the_case_of_a_name_is_changed()
{
    Rig rig;
    rig.card.files["part.gcode"] = "x";
    rig.move("gcodes/part.gcode", "gcodes/Part.gcode");
    TEST_ASSERT_EQUAL(1, rig.card.files.count("Part.gcode"));
    ASSERT_HOLDS(rig.notice, "\"action\":\"move_file\"");
}

void test_the_path_of_a_download_is_read_from_its_address()
{
    char path[gcode::PATH_CAPACITY];
    const std::string root = "/server/files/gcodes/";
    const std::string longest(95, 'n');
    const std::string good[][2] = {{"a.gcode", "a.gcode"},
                                   {"dir/a%20b+c.gcode?t=1", "dir/a b+c.gcode"},
                                   {"pe%C3%a7a.gcode", "pe\xC3\xA7"
                                                       "a.gcode"},
                                   {"50%25.gcode", "50%.gcode"},
                                   {longest, longest}};
    for (const auto& row : good) {
        TEST_ASSERT_TRUE_MESSAGE(web::downloadPath((root + row[0]).c_str(), path), row[0].c_str());
        TEST_ASSERT_EQUAL_STRING(row[1].c_str(), path);
    }
    const std::string bad[] = {"",      "?t=1", "%2e%2e/a",   "../a",  "a%00b",
                               "a%",    "a%2",  "a%zz",       "a%5Cb", ".upload.part",
                               "a%0ab", "dir/", longest + "n"};
    for (const auto& row : bad) {
        TEST_ASSERT_FALSE_MESSAGE(web::downloadPath((root + row).c_str(), path), row.c_str());
    }
    TEST_ASSERT_FALSE(web::downloadPath("/server/files/config/a", path));
}

void test_nothing_is_deleted_or_moved_during_a_job()
{
    Rig rig;
    fillFolder(rig.card);
    for (const auto kind : {web::FileCall::Kind::DeleteFile, web::FileCall::Kind::DeleteDir,
                            web::FileCall::Kind::Move}) {
        rig.call(kind, "gcodes/dir", true, "gcodes/x");
        rig.refused("403");
    }
    TEST_ASSERT_EQUAL(6, rig.card.files.size());
}

} // namespace

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_folder_is_listed_without_its_hidden_names);
    RUN_TEST(test_the_settings_are_saved_and_read_back);
    RUN_TEST(test_settings_left_by_a_cut_save_are_read);
    RUN_TEST(test_the_space_of_a_large_card_does_not_wrap);
    RUN_TEST(test_a_folder_of_100_is_listed_whole_and_one_too_large_is_an_error);
    RUN_TEST(test_a_folder_that_fails_to_be_read_is_an_error);
    RUN_TEST(test_a_path_outside_the_root_is_refused);
    RUN_TEST(test_a_folder_is_made_and_told);
    RUN_TEST(test_no_folder_is_made_during_a_job);
    RUN_TEST(test_a_file_is_deleted_and_told);
    RUN_TEST(test_a_folder_is_deleted_with_what_it_holds);
    RUN_TEST(test_a_long_name_does_not_keep_its_folder);
    RUN_TEST(test_a_delete_that_fails_midway_keeps_the_rest_and_is_told);
    RUN_TEST(test_a_job_that_starts_stops_the_delete_of_a_folder);
    RUN_TEST(test_a_file_and_a_folder_are_moved_and_told);
    RUN_TEST(test_the_longest_paths_fit_the_notice);
    RUN_TEST(test_a_move_over_a_name_or_out_of_the_root_is_refused);
    RUN_TEST(test_a_folder_does_not_go_into_itself);
    RUN_TEST(test_the_case_of_a_name_is_changed);
    RUN_TEST(test_the_path_of_a_download_is_read_from_its_address);
    RUN_TEST(test_nothing_is_deleted_or_moved_during_a_job);
    return UNITY_END();
}
