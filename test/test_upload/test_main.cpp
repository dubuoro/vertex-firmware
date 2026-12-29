// The multipart upload of a file, as a browser sends it, into the card (#293).
#include <algorithm>
#include <cstring>
#include <string>
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/web/Catalog.hpp"
#include "vertex/web/Expect.hpp"
#include "vertex/web/Pace.hpp"
#include "vertex/web/Upload.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

#define ASSERT_HOLDS(text, part) TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, part), text)

constexpr const char* TYPE = "multipart/form-data; boundary=----Bound123";

std::string part(const std::string& name, const std::string& value, const std::string& file = "")
{
    std::string out = "------Bound123\r\nContent-Disposition: form-data; name=\"" + name + "\"";
    if (!file.empty()) {
        out += "; filename=\"" + file + "\"\r\nContent-Type: application/octet-stream";
    }
    return out + "\r\n\r\n" + value + "\r\n";
}

std::string body(const std::string& name, const std::string& data, const std::string& path = "")
{
    return part("file", data, name) + part("root", "gcodes") + part("path", path) +
           "------Bound123--\r\n";
}

struct Rig
{
    // The body in pieces of `step` bytes, the first of `first`.
    int send(const std::string& sent, size_t first = SIZE_MAX, size_t step = SIZE_MAX)
    {
        TEST_ASSERT_TRUE(upload.begin(TYPE));
        size_t length = std::min(first, sent.size());
        for (size_t at = 0; at < sent.size();) {
            (void)upload.feed(reinterpret_cast<const uint8_t*>(sent.data()) + at, length);
            at += length;
            length = std::min(step, sent.size() - at);
        }
        return upload.finish(reply, sizeof reply, notice, sizeof notice);
    }
    void refused(int status, int expected)
    {
        TEST_ASSERT_EQUAL_MESSAGE(expected, status, reply);
        ASSERT_HOLDS(reply, "\"error\":{");
        TEST_ASSERT_EQUAL_STRING("", notice);
        TEST_ASSERT_FALSE(card.writing);
    }

    host::FakeCardStore card;
    web::Catalog catalog;
    web::Upload upload{card, catalog};
    char reply[512] = {};
    char notice[512] = {};
};

// What holds the start of the boundary and is not it.
const std::string DATA = std::string("G1 X1\r\n--\r\n------Bound12\r\n\0bin", 30);

void test_a_file_is_written_wherever_the_chunks_are_cut()
{
    const std::string sent = body("a b.gcode", DATA, "dir");
    for (size_t cut = 1; cut < sent.size(); ++cut) {
        Rig rig;
        rig.card.folders.insert("dir");
        TEST_ASSERT_EQUAL_MESSAGE(201, rig.send(sent, cut), rig.reply);
        TEST_ASSERT_TRUE_MESSAGE(rig.card.files["dir/a b.gcode"] == DATA,
                                 std::to_string(cut).c_str());
    }
    Rig rig;
    rig.card.folders.insert("dir");
    rig.card.modified = 1798519650;
    TEST_ASSERT_EQUAL(201, rig.send(sent, 1, 1));
    TEST_ASSERT_TRUE(rig.card.files["dir/a b.gcode"] == DATA);
    ASSERT_HOLDS(rig.reply, "{\"item\":{\"path\":\"dir/a b.gcode\",\"root\":\"gcodes\"");
    ASSERT_HOLDS(rig.reply, "\"size\":30");
    ASSERT_HOLDS(rig.reply, "\"print_started\":false,\"print_queued\":false}");
    ASSERT_HOLDS(rig.reply, "\"action\":\"create_file\"");
    ASSERT_HOLDS(rig.notice, "notify_filelist_changed");
    ASSERT_HOLDS(rig.reply, "\"modified\":1798519650");
    ASSERT_HOLDS(rig.notice, "\"modified\":1798519650");
}

void test_a_large_file_in_large_chunks()
{
    Rig rig;
    std::string data;
    for (int i = 0; i < 5000; ++i) {
        data += "G1 X" + std::to_string(i) + "\n";
    }
    TEST_ASSERT_EQUAL(201, rig.send(body("big.gcode", data), 8192, 8192));
    TEST_ASSERT_TRUE(rig.card.files["big.gcode"] == data);
}

void test_a_file_is_printed_when_asked_and_saved()
{
    const std::string file = part("file", DATA, "a.gcode");
    const std::string end = "------Bound123--\r\n";
    Rig rig;
    char path[gcode::PATH_CAPACITY];
    const auto taken = [&rig, &path] {
        rig.upload.takePrint(path);
        return static_cast<const char*>(path);
    };
    TEST_ASSERT_EQUAL(201, rig.send(file + part("print", "true") + end));
    TEST_ASSERT_EQUAL_STRING("a.gcode", taken());
    TEST_ASSERT_EQUAL_STRING("", taken()); // once: a later notice starts nothing
    ASSERT_HOLDS(rig.reply, "\"print_started\":true");
    TEST_ASSERT_EQUAL(201, rig.send(file + part("print", "false") + end));
    TEST_ASSERT_EQUAL_STRING("", taken());
    rig.card.fail_write = true;
    rig.refused(rig.send(file + part("print", "true") + end), 500);
    TEST_ASSERT_EQUAL_STRING("", taken());
}

void test_an_empty_file_with_no_path_replaces_the_one_there()
{
    Rig rig;
    rig.card.files["e.gcode"] = "old";
    const std::string sent = part("file", "", "e.gcode") + "------Bound123--\r\n";
    TEST_ASSERT_EQUAL(201, rig.send(sent));
    TEST_ASSERT_TRUE(rig.card.files["e.gcode"].empty());
}

void test_a_name_that_leaves_the_root_or_does_not_fit_leaves_no_file()
{
    const std::string bad[][2] = {
        {"a.gcode", ".."},          {"a.gcode", "x/../.."},
        {"a\\b.gcode", ""},         {"a/b.gcode", ""},
        {".upload.part", ""},       {"a\tb", ""},
        {std::string(96, 'n'), ""}, {std::string(60, 'n'), std::string(40, 'd')}};
    for (const auto& row : bad) {
        Rig rig;
        rig.refused(rig.send(body(row[0], "x", row[1])), 400);
        TEST_ASSERT_TRUE(rig.card.files.empty());
    }
}

void test_a_cut_or_a_card_that_fails_keeps_the_file_there()
{
    const std::string sent = body("a.gcode", DATA);
    {
        Rig rig;
        rig.card.files["a.gcode"] = "old";
        rig.refused(rig.send(sent.substr(0, sent.size() / 2)), 400);
        TEST_ASSERT_EQUAL_STRING("old", rig.card.files["a.gcode"].c_str());
    }
    {
        Rig rig;
        rig.card.fail_write = true;
        rig.refused(rig.send(sent), 500);
    }
    {
        Rig rig;
        rig.refused(rig.send(body("a.gcode", "x", "nowhere")), 500);
    }
}

void test_a_file_of_the_name_of_a_folder_leaves_the_folder()
{
    Rig rig;
    rig.card.folders.insert("parts");
    rig.refused(rig.send(body("parts", "x")), 500);
    TEST_ASSERT_EQUAL(1, rig.card.folders.count("parts"));
    TEST_ASSERT_TRUE(rig.card.files.empty());
}

void test_a_refusal_from_outside_discards_the_file()
{
    Rig rig;
    const std::string sent = body("a.gcode", DATA);
    TEST_ASSERT_TRUE(rig.upload.begin(TYPE));
    TEST_ASSERT_TRUE(rig.upload.feed(reinterpret_cast<const uint8_t*>(sent.data()), 120));
    rig.upload.refuse(403, "a job is running");
    TEST_ASSERT_FALSE(rig.upload.feed(reinterpret_cast<const uint8_t*>(sent.data()), 1));
    rig.refused(rig.upload.finish(rig.reply, sizeof rig.reply, rig.notice, sizeof rig.notice), 403);
    TEST_ASSERT_TRUE(rig.card.temporary.empty());
}

constexpr uint64_t SECOND = 2'000'000; // ticks

void test_a_transfer_that_crawls_is_given_up()
{
    web::Pace pace;
    pace.begin();
    // 2 KB a second, for a minute.
    for (uint64_t s = 0; s <= 60; ++s) {
        TEST_ASSERT_TRUE(pace.keeps(core::Tick(s * SECOND), 2048));
    }
    // Then one byte a second.
    bool kept = true;
    for (uint64_t s = 61; s <= 90 && kept; ++s) {
        kept = pace.keeps(core::Tick(s * SECOND), 1);
    }
    TEST_ASSERT_FALSE(kept);
    // The next one starts its own count.
    pace.begin();
    TEST_ASSERT_TRUE(pace.keeps(core::Tick(1000 * SECOND), 1));
}

void test_a_transfer_is_held_to_150_kb_a_second()
{
    web::Pace pace;
    const auto hold = [&pace](uint64_t at) {
        return pace.holdFor(core::Tick(at), 15360).count(); // 15 KB are worth 0.1 s
    };
    pace.begin();
    TEST_ASSERT_EQUAL_UINT64(0, hold(SECOND));
    TEST_ASSERT_EQUAL_UINT64(SECOND / 10, hold(SECOND)); // it came at once
    // The 40 ms spent on the piece are part of its 0.1 s.
    TEST_ASSERT_EQUAL_UINT64(SECOND * 6 / 100, hold(SECOND + SECOND * 14 / 100));
    // A stall earns one piece and no burst.
    TEST_ASSERT_EQUAL_UINT64(0, hold(20 * SECOND));
    TEST_ASSERT_EQUAL_UINT64(SECOND / 10, hold(20 * SECOND));
    // The next one goes on at the rate: small ones in a row are held as a large one is.
    pace.begin();
    TEST_ASSERT_EQUAL_UINT64(SECOND * 2 / 10, hold(20 * SECOND));
    // Come later, it owes nothing.
    pace.begin();
    TEST_ASSERT_EQUAL_UINT64(0, hold(21 * SECOND));
}

// A board without a clock gives every file the same date, and the size may be the same too.
void test_the_file_replaced_is_forgotten()
{
    Rig rig;
    static web::CatalogEntry entries[web::Catalog::CAPACITY];
    uint8_t piece[64];
    rig.catalog.begin(entries, piece, sizeof piece);
    web::CatalogEntry* entry = rig.catalog.enter("a.gcode", 3, 0);
    TEST_ASSERT_NOT_NULL(entry);
    rig.card.files["a.gcode"] = "G28";
    TEST_ASSERT_TRUE(rig.catalog.read(rig.card, *entry));
    TEST_ASSERT_NULL(rig.catalog.unknown());
    TEST_ASSERT_EQUAL(201, rig.send(body("a.gcode", "abc")));
    TEST_ASSERT_FALSE(rig.catalog.enter("a.gcode", 3, 0)->known);
}

void test_only_multipart_with_a_boundary_is_taken()
{
    Rig rig;
    for (const char* bad :
         {"text/plain", "multipart/form-data", "multipart/form-data; boundary="}) {
        TEST_ASSERT_FALSE_MESSAGE(rig.upload.begin(bad), bad);
    }
    const std::string longest = "multipart/form-data; boundary=" + std::string(71, 'b');
    TEST_ASSERT_FALSE(rig.upload.begin(longest.c_str()));
}

// How often a request, read `step` bytes at a time, is told to go on.
int told(web::Expect& expect, const std::string& request, size_t step = 128, int id = 1)
{
    int count = 0;
    for (size_t at = 0; at < request.size(); at += step) {
        count += expect.feed(id, request.data() + at, std::min(step, request.size() - at)) ? 1 : 0;
    }
    return count;
}

const std::string POST = "POST /server/files/upload HTTP/1.1\r\nHost: a\r\n";
const std::string EXPECTS = POST + "Expect: 100-continue\r\nContent-Length: 9\r\n\r\n";

void test_a_client_that_waits_is_told_once_wherever_the_reads_are_cut()
{
    for (size_t step = 1; step <= EXPECTS.size(); ++step) {
        web::Expect expect;
        expect.begin(1);
        TEST_ASSERT_EQUAL(1, told(expect, EXPECTS, step));
        // The next request of the connection is its own.
        TEST_ASSERT_EQUAL(0, told(expect, POST + "\r\n", step));
        TEST_ASSERT_EQUAL(1, told(expect, EXPECTS, step));
    }
}

void test_a_client_is_told_only_at_the_end_of_the_headers()
{
    web::Expect expect;
    expect.begin(1);
    TEST_ASSERT_FALSE(expect.feed(1, EXPECTS.data(), EXPECTS.size() - 1));
    TEST_ASSERT_TRUE(expect.feed(1, "\n", 1));
}

void test_the_header_is_taken_in_any_case_and_spacing()
{
    for (const char* header : {"expect:100-continue", "EXPECT: \t100-Continue \t"}) {
        web::Expect expect;
        expect.begin(1);
        TEST_ASSERT_EQUAL_MESSAGE(1, told(expect, POST + header + "\r\n\r\n"), header);
    }
}

void test_other_headers_are_not_taken_for_it()
{
    for (const char* header :
         {"X-Expect: 100-continue", "Expect: 100-continued", "Expect: 100-contin",
          "Expect : 100-continue", "Expect: 100 -continue", "A: Expect: 100-continue", "Expect:"}) {
        web::Expect expect;
        expect.begin(1);
        TEST_ASSERT_EQUAL_MESSAGE(0, told(expect, POST + header + "\r\n\r\n"), header);
    }
}

void test_a_client_that_already_sends_the_body_is_not_told()
{
    web::Expect expect;
    expect.begin(1);
    TEST_ASSERT_EQUAL(0, told(expect, EXPECTS + "body", SIZE_MAX));
}

// A request cut after the header leaves nothing to the next, nor to a descriptor used again.
void test_a_request_cut_short_leaves_nothing_to_another_connection()
{
    const std::string cut = POST + "Expect: 100-continue\r\n";
    web::Expect expect;
    expect.begin(1);
    TEST_ASSERT_EQUAL(0, told(expect, cut));
    TEST_ASSERT_EQUAL(0, told(expect, POST + "\r\n", 128, 2));
    TEST_ASSERT_EQUAL(0, told(expect, cut, 128, 2));
    expect.begin(2);
    TEST_ASSERT_EQUAL(0, told(expect, POST + "\r\n", 128, 2));
}

} // namespace

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_file_is_written_wherever_the_chunks_are_cut);
    RUN_TEST(test_a_large_file_in_large_chunks);
    RUN_TEST(test_a_file_is_printed_when_asked_and_saved);
    RUN_TEST(test_an_empty_file_with_no_path_replaces_the_one_there);
    RUN_TEST(test_a_name_that_leaves_the_root_or_does_not_fit_leaves_no_file);
    RUN_TEST(test_a_cut_or_a_card_that_fails_keeps_the_file_there);
    RUN_TEST(test_a_file_of_the_name_of_a_folder_leaves_the_folder);
    RUN_TEST(test_a_refusal_from_outside_discards_the_file);
    RUN_TEST(test_a_transfer_that_crawls_is_given_up);
    RUN_TEST(test_the_file_replaced_is_forgotten);
    RUN_TEST(test_a_transfer_is_held_to_150_kb_a_second);
    RUN_TEST(test_only_multipart_with_a_boundary_is_taken);
    RUN_TEST(test_a_client_that_waits_is_told_once_wherever_the_reads_are_cut);
    RUN_TEST(test_a_client_is_told_only_at_the_end_of_the_headers);
    RUN_TEST(test_the_header_is_taken_in_any_case_and_spacing);
    RUN_TEST(test_other_headers_are_not_taken_for_it);
    RUN_TEST(test_a_client_that_already_sends_the_body_is_not_told);
    RUN_TEST(test_a_request_cut_short_leaves_nothing_to_another_connection);
    return UNITY_END();
}
