// The index of the files of the interface, as tools/pack_www.py writes it (#184).
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <unity.h>

#include "vertex/web/Files.hpp"

using vertex::web::File;
using vertex::web::Files;

void setUp() {}
void tearDown() {}

namespace
{

constexpr size_t ENTRY = 128;

struct Image
{
    static constexpr uint32_t COUNT = 3;
    static constexpr uint32_t DATA = 16 + COUNT * ENTRY;
    uint8_t bytes[DATA + 64] = {};

    Image()
    {
        std::memcpy(bytes, "VWWW", 4);
        word(4, 1);
        word(8, COUNT);
        word(12, DATA);
        entry(0, "/index.html", "text/html", DATA, 4);
        entry(1, "/assets/app-1a2b.js", "text/javascript", DATA + 4, 2);
        entry(2, "/config.json", "application/json", DATA + 8, 2);
        std::memcpy(bytes + DATA, "HTMLJS\0\0{}", 10);
    }
    void word(size_t at, uint32_t value)
    {
        for (int i = 0; i < 4; ++i) {
            bytes[at + static_cast<size_t>(i)] = static_cast<uint8_t>(value >> (8 * i));
        }
    }
    void entry(size_t i, const char* path, const char* type, uint32_t offset, uint32_t size)
    {
        uint8_t* at = bytes + 16 + i * ENTRY;
        std::memcpy(at, path, std::strlen(path));
        std::memcpy(at + 84, type, std::strlen(type));
        word(16 + i * ENTRY + 112, offset);
        word(16 + i * ENTRY + 116, size);
    }
    bool open(Files& files) const { return files.open(bytes, sizeof bytes); }
};

#define ASSERT_DATA(file, text) TEST_ASSERT_EQUAL_MEMORY(text, (file).data, (file).size)

void test_a_file_is_found_with_its_data_and_type()
{
    const Image image;
    Files files;
    TEST_ASSERT_TRUE(image.open(files));
    File file;
    TEST_ASSERT_TRUE(files.find("/config.json", file));
    TEST_ASSERT_EQUAL(2, file.size);
    ASSERT_DATA(file, "{}");
    TEST_ASSERT_EQUAL_STRING("application/json", file.type);
}

void test_the_root_and_a_route_of_the_page_are_the_index()
{
    const Image image;
    Files files;
    TEST_ASSERT_TRUE(image.open(files));
    for (const char* path : {"/", "/console", "/settings/machine"}) {
        File file;
        TEST_ASSERT_TRUE_MESSAGE(files.find(path, file), path);
        ASSERT_DATA(file, "HTML");
    }
}

void test_a_missing_file_with_an_extension_is_not_found()
{
    const Image image;
    Files files;
    TEST_ASSERT_TRUE(image.open(files));
    File file;
    TEST_ASSERT_FALSE(files.find("/assets/gone.js", file));
    TEST_ASSERT_FALSE(files.find("/server/files/config/.theme/maintenance.json", file));
    TEST_ASSERT_FALSE(files.find("", file));
}

void test_the_query_is_not_part_of_the_path()
{
    const Image image;
    Files files;
    TEST_ASSERT_TRUE(image.open(files));
    File file;
    TEST_ASSERT_TRUE(files.find("/config.json?v=1.2", file));
    ASSERT_DATA(file, "{}");
    TEST_ASSERT_TRUE(files.find("/?x=a.b", file));
    ASSERT_DATA(file, "HTML");
}

void test_only_the_files_under_assets_are_immutable()
{
    const Image image;
    Files files;
    TEST_ASSERT_TRUE(image.open(files));
    File file;
    TEST_ASSERT_TRUE(files.find("/assets/app-1a2b.js", file));
    TEST_ASSERT_TRUE(file.immutable);
    TEST_ASSERT_TRUE(files.find("/index.html", file));
    TEST_ASSERT_FALSE(file.immutable);
}

void test_an_erased_partition_is_not_opened()
{
    static uint8_t erased[1024];
    std::memset(erased, 0xFF, sizeof erased);
    Files files;
    TEST_ASSERT_FALSE(files.open(erased, sizeof erased));
    File file;
    TEST_ASSERT_FALSE(files.find("/", file));
    TEST_ASSERT_FALSE(files.open(erased, 0));
}

void test_an_entry_outside_the_image_refuses_the_image()
{
    const uint32_t bad[][2] = {
        {sizeof(Image::bytes), 1}, {Image::DATA, 65}, {0xFFFFFFF0U, 0x20U}, {Image::DATA, ~0U}};
    for (const auto& row : bad) {
        Image image;
        image.entry(2, "/config.json", "application/json", row[0], row[1]);
        Files files;
        TEST_ASSERT_FALSE(image.open(files));
    }
}

void test_a_count_larger_than_the_image_holds_is_refused()
{
    for (const uint32_t count : {5U, 0x02000000U, 0xFFFFFFFFU}) {
        Image image;
        image.word(8, count);
        Files files;
        TEST_ASSERT_FALSE(image.open(files));
    }
}

void test_a_path_or_type_with_no_terminator_refuses_the_image()
{
    for (const size_t field : {size_t{0}, size_t{84}}) {
        Image image;
        std::memset(image.bytes + 16 + field, 'a', field == 0 ? 84 : 28);
        Files files;
        TEST_ASSERT_FALSE(image.open(files));
    }
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_file_is_found_with_its_data_and_type);
    RUN_TEST(test_the_root_and_a_route_of_the_page_are_the_index);
    RUN_TEST(test_a_missing_file_with_an_extension_is_not_found);
    RUN_TEST(test_the_query_is_not_part_of_the_path);
    RUN_TEST(test_only_the_files_under_assets_are_immutable);
    RUN_TEST(test_an_erased_partition_is_not_opened);
    RUN_TEST(test_an_entry_outside_the_image_refuses_the_image);
    RUN_TEST(test_a_count_larger_than_the_image_holds_is_refused);
    RUN_TEST(test_a_path_or_type_with_no_terminator_refuses_the_image);
    return UNITY_END();
}
