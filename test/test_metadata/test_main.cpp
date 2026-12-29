// What a slicer writes into its files, read for Mainsail (#300).
#include <atomic>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/web/CardFiles.hpp"
#include "vertex/web/Catalog.hpp"
#include "vertex/web/Metadata.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

#define ASSERT_HOLDS(text, part) TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, part), text)
#define ASSERT_LACKS(text, part) TEST_ASSERT_NULL_MESSAGE(std::strstr(text, part), text)

using Kind = web::FileCall::Kind;

const uint8_t* bytes(const std::string& text)
{
    return reinterpret_cast<const uint8_t*>(text.data());
}

// The head and the tail of a file of OrcaSlicer 2.4.2, 4m 54s and one picture of 160x120.
std::string orca()
{
    std::ifstream in("test/data/orca.gcode", std::ios::binary);
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    TEST_ASSERT_TRUE_MESSAGE(text.size() > 20000, "test/data/orca.gcode not read");
    return text;
}

std::string picture(const std::string& mark, const std::string& size, const std::string& digits)
{
    return "; " + mark + " begin " + size + " " + std::to_string(digits.size()) + "\n; " + digits +
           "\n; " + mark + " end\n";
}

struct Rig
{
    Rig() { catalog.begin(entries, piece, sizeof piece); }
    void call(Kind kind, const char* path, const char* dest = "")
    {
        web::FileCall file{};
        file.kind = kind;
        std::snprintf(file.id, sizeof file.id, "7");
        std::snprintf(file.path, sizeof file.path, "%s", path);
        std::snprintf(file.dest, sizeof file.dest, "%s", dest);
        web::runFileCall(card, catalog, file, job, reply, sizeof reply, notice, sizeof notice);
    }
    bool next() { return web::readNextFile(card, catalog, notice, sizeof notice); }
    web::Metadata read(const std::string& text)
    {
        card.files["x.gcode"] = text;
        web::Metadata out;
        web::readMetadata(card, "x.gcode", static_cast<uint32_t>(text.size()), piece, sizeof piece,
                          out);
        return out;
    }

    static web::CatalogEntry entries[web::Catalog::CAPACITY];
    host::FakeCardStore card;
    web::Catalog catalog;
    std::atomic<bool> job{false};
    uint8_t piece[4096] = {};
    char reply[32768] = {};
    char notice[512] = {};
};
web::CatalogEntry Rig::entries[web::Catalog::CAPACITY];

void test_a_file_of_orca_says_its_time_and_picture()
{
    Rig rig;
    const std::string text = orca();
    const web::Metadata data = rig.read(text);
    TEST_ASSERT_EQUAL_UINT32(4 * 60 + 54, data.estimate_s);
    TEST_ASSERT_EQUAL_UINT32(0, data.small.length);
    TEST_ASSERT_EQUAL(160, data.large.width);
    TEST_ASSERT_EQUAL(120, data.large.height);
    TEST_ASSERT_FALSE(data.large.jpg);

    // The picture is whole: a PNG from its signature to its last chunk, of the size told.
    std::string part = text.substr(data.large.offset, data.large.length);
    web::PictureReader reader;
    size_t made = 0;
    TEST_ASSERT_TRUE(
        reader.decode(bytes(part), part.size(), reinterpret_cast<uint8_t*>(&part[0]), made));
    TEST_ASSERT_EQUAL_UINT32(data.large.bytes, made);
    TEST_ASSERT_EQUAL_MEMORY("\x89PNG\r\n\x1a\n", part.data(), 8);
    TEST_ASSERT_EQUAL_MEMORY("IEND\xae\x42\x60\x82", part.data() + made - 8, 8);
}

void test_the_pieces_are_cut_anywhere()
{
    const std::string text = orca().substr(0, 2900);
    const std::string tail = "; estimated printing time (normal mode) = 1h 2m 3s\n";
    web::Metadata whole;
    web::MetadataReader(whole).head(bytes(text), text.size());
    TEST_ASSERT_NOT_EQUAL(0, whole.large.length);
    for (size_t cut = 1; cut < text.size(); ++cut) {
        web::Metadata data;
        web::MetadataReader reader(data);
        if (reader.head(bytes(text), cut)) {
            (void)reader.head(bytes(text) + cut, text.size() - cut);
        }
        TEST_ASSERT_EQUAL_UINT32(whole.large.offset, data.large.offset);
        TEST_ASSERT_EQUAL_UINT32(whole.large.length, data.large.length);
        TEST_ASSERT_EQUAL_UINT32(whole.large.bytes, data.large.bytes);
    }
    for (size_t cut = 1; cut < tail.size(); ++cut) {
        web::Metadata data;
        web::MetadataReader reader(data);
        reader.tail(bytes(tail), cut);
        reader.tail(bytes(tail) + cut, tail.size() - cut);
        TEST_ASSERT_EQUAL_UINT32(3723, data.estimate_s);
    }
}

void test_the_time_of_each_slicer()
{
    Rig rig;
    const std::string start = "G28\n; estimated printing time (normal mode) = ";
    TEST_ASSERT_EQUAL_UINT32(93784, rig.read(start + "1d 2h 3m 4s\n").estimate_s);
    TEST_ASSERT_EQUAL_UINT32(59, rig.read(start + "59s\r\n").estimate_s);
    TEST_ASSERT_EQUAL_UINT32(7200, rig.read(start + "2h\n").estimate_s);
    TEST_ASSERT_EQUAL_UINT32(6666, rig.read(";FLAVOR:Marlin\n;TIME:6666\nG28\n").estimate_s);
    for (const char* none : {"", "G28\n", "; estimated printing time (silent mode) = 5s\nG28\n",
                             ";TIME:99999999999999\nG28\n",
                             "; estimated printing time (normal "
                             "mode) = soon\nG28\n"}) {
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, rig.read(none).estimate_s, none);
    }
    // One further from the end than the settings of a slicer is not looked for.
    TEST_ASSERT_EQUAL_UINT32(0, rig.read(start + "5s\n" + std::string(70000, '\n')).estimate_s);
    TEST_ASSERT_EQUAL_UINT32(5, rig.read(start + "5s\n" + std::string(60000, '\n')).estimate_s);
}

void test_the_pictures_that_a_browser_shows_are_taken()
{
    Rig rig;
    web::Metadata data = rig.read(
        picture("thumbnail", "16x16", "AAAA") + picture("thumbnail_QOI", "48x48", "BBBB") +
        picture("thumbnail_JPG", "32x32", "QUJD") + picture("thumbnail", "100x100", "QUJDRA==") +
        picture("thumbnail", "300x300", "QUJDREU=") + "G28\n" +
        picture("thumbnail", "64x64", "AAAA"));
    TEST_ASSERT_EQUAL(32, data.small.width);
    TEST_ASSERT_TRUE(data.small.jpg);
    TEST_ASSERT_EQUAL_UINT32(3, data.small.bytes);
    TEST_ASSERT_EQUAL(300, data.large.width); // Mainsail shows none under 128
    TEST_ASSERT_FALSE(data.large.jpg);
    TEST_ASSERT_EQUAL_UINT32(5, data.large.bytes);
    // One that does not end, or with nothing in it, is none.
    data = rig.read("; thumbnail begin 160x120 8\n; QUJDRA==\nG28\n");
    TEST_ASSERT_EQUAL_UINT32(0, data.large.length);
    data = rig.read("; thumbnail begin 160x120 0\n; thumbnail end\nG28\n");
    TEST_ASSERT_EQUAL_UINT32(0, data.large.length);
    // And a card that fails says nothing.
    rig.card.fail_read = true;
    TEST_ASSERT_EQUAL_UINT32(0, rig.read(orca()).estimate_s);
}

void test_a_picture_is_decoded_wherever_it_is_cut()
{
    const std::string text = "; QUJD\r\n; REVG\n; Rw==\n";
    for (size_t cut = 0; cut <= text.size(); ++cut) {
        web::PictureReader reader;
        uint8_t out[32];
        size_t first = 0;
        size_t second = 0;
        TEST_ASSERT_TRUE(reader.decode(bytes(text), cut, out, first));
        TEST_ASSERT_TRUE(reader.decode(bytes(text) + cut, text.size() - cut, out + first, second));
        TEST_ASSERT_EQUAL(7, first + second);
        TEST_ASSERT_EQUAL_MEMORY("ABCDEFG", out, 7);
    }
    for (const std::string& bad : {std::string("QU*D"), std::string("QU\0D", 4)}) {
        web::PictureReader reader;
        uint8_t out[8];
        size_t made = 0;
        TEST_ASSERT_FALSE(reader.decode(bytes(bad), bad.size(), out, made));
    }
}

void test_a_list_says_what_was_read_and_opens_no_file()
{
    Rig rig;
    rig.card.files["a.gcode"] = orca();
    rig.card.files["notes.txt"] = orca();
    rig.card.files["plain.gcode"] = "G28\n";
    rig.call(Kind::List, "gcodes");
    TEST_ASSERT_EQUAL(0, rig.card.reads);
    ASSERT_LACKS(rig.reply, "estimated_time");
    // Each is read once, and the clients are told of what says something.
    int told = 0;
    int read = 0;
    for (; rig.next(); ++read) {
        if (rig.notice[0] != '\0') {
            ++told;
            ASSERT_HOLDS(rig.notice, "\"path\":\"a.gcode\"");
            ASSERT_HOLDS(rig.notice, "\"action\":\"modify_file\"");
        }
    }
    TEST_ASSERT_EQUAL(2, read);
    TEST_ASSERT_EQUAL(1, told);
    const int reads = rig.card.reads;
    rig.call(Kind::List, "gcodes");
    ASSERT_HOLDS(rig.reply,
                 "\"permissions\":\"rw\",\"estimated_time\":294,\"thumbnails\":[{\"width\":48,"
                 "\"height\":48,");
    ASSERT_HOLDS(rig.reply, "{\"width\":160,\"height\":120,");
    TEST_ASSERT_FALSE(rig.next());
    TEST_ASSERT_EQUAL(reads, rig.card.reads);
    // One of another size is another file.
    rig.card.files["a.gcode"] = "G28\n";
    rig.call(Kind::List, "gcodes");
    ASSERT_LACKS(rig.reply, "estimated_time");
    TEST_ASSERT_TRUE(rig.next());
}

void test_a_file_of_orca_says_its_settings()
{
    Rig rig;
    rig.card.files["a.gcode"] = orca();
    rig.call(Kind::Metadata, "gcodes/a.gcode");
    for (const char* part :
         {"\"object_height\":0.200", "\"layer_count\":1.000", "\"layer_height\":0.200",
          "\"first_layer_height\":0.200", "\"nozzle_diameter\":0.400",
          "\"first_layer_extr_temp\":245.000", "\"first_layer_bed_temp\":70.000",
          "\"filament_total\":306.860", "\"filament_weight_total\":0.940",
          "\"filament_name\":\"Voolt3D PETG HF @Vertex MK1 0.4 nozzle\"",
          "\"filament_type\":\"PETG\"", "\"filament_colors\":[\"#000000\"]",
          "\"slicer\":\"OrcaSlicer\"", "\"slicer_version\":\"2.4.2\""}) {
        ASSERT_HOLDS(rig.reply, part);
    }
    ASSERT_LACKS(rig.reply, "chamber_temp"); // 0 in the file: it has none
}

void test_a_setting_that_cannot_be_told_is_left_out()
{
    Rig rig;
    const auto ask = [&rig](const char* text) {
        rig.card.files["a.gcode"] = text;
        rig.call(Kind::Metascan, "gcodes/a.gcode");
    };
    ask("G28\n; layer_height = nil\n; first_layer_height = 75%\n; nozzle_diameter = -1\n"
        "; filament_type = \n; min_layer_height = 0.1\n");
    ASSERT_LACKS(rig.reply, "_height");
    ASSERT_LACKS(rig.reply, "nozzle_diameter");
    ASSERT_LACKS(rig.reply, "filament");
    ASSERT_LACKS(rig.reply, "slicer");
    // Of several extruders the first, and the first that a file says of anything.
    ask("G28\n; nozzle_diameter = 0.6,0.4\n; nozzle_diameter = 0.8\n"
        "; filament_type = PLA;PETG\n; filament_settings_id = \"A; b\";\"C\"\n");
    ASSERT_HOLDS(rig.reply, "\"nozzle_diameter\":0.600");
    ASSERT_HOLDS(rig.reply, "\"filament_type\":\"PLA\"");
    ASSERT_HOLDS(rig.reply, "\"filament_name\":\"A; b\"");
}

// A browser closes the connection at a text that is not UTF-8.
void test_a_text_is_utf8_wherever_it_is_cut()
{
    Rig rig;
    const auto name = [&rig](const std::string& text) {
        rig.card.files["a.gcode"] = "G28\n; filament_settings_id = " + text + "\n";
        rig.call(Kind::Metascan, "gcodes/a.gcode");
        const char* start = std::strstr(rig.reply, "\"filament_name\":\"");
        TEST_ASSERT_NOT_NULL(start);
        start += 17;
        return std::string(start, std::strcspn(start, "\""));
    };
    TEST_ASSERT_EQUAL_STRING("N\xC3\xA1ilon \xE2\x82\xAC",
                             name("N\xC3\xA1ilon \xE2\x82\xAC").c_str());
    TEST_ASSERT_EQUAL_STRING("N?ilon ?", name("N\xE1ilon \xC3").c_str());
    TEST_ASSERT_EQUAL_STRING("??", name("\xC0\x80").c_str());
    for (size_t before = 40; before < 52; ++before) {
        const std::string cut = name(std::string(before, 'n') + "\xE2\x82\xAC\xE2\x82\xAC");
        for (size_t i = cut.find('\xE2'); i != std::string::npos; i = cut.find('\xE2', i + 3)) {
            TEST_ASSERT_EQUAL_STRING("\xE2\x82\xAC", cut.substr(i, 3).c_str());
        }
    }
}

void test_a_file_with_settings_alone_is_told_to_the_clients()
{
    Rig rig;
    rig.card.files["a.gcode"] = "G28\n; layer_height = 0.2\n";
    rig.call(Kind::List, "gcodes");
    TEST_ASSERT_TRUE(rig.next());
    ASSERT_HOLDS(rig.notice, "\"action\":\"modify_file\"");
}

void test_a_list_that_does_not_fit_comes_with_the_names_alone()
{
    Rig rig;
    for (int i = 0; i < 150; ++i) {
        rig.card.files[std::string(80, 'n') + std::to_string(100 + i) + ".gcode"] =
            picture("thumbnail", "160x120", "QUJD") + ";TIME:5\nG28\n";
    }
    rig.call(Kind::List, "gcodes");
    while (rig.next()) {
    }
    rig.call(Kind::List, "gcodes");
    ASSERT_HOLDS(rig.reply, "n100.gcode\"");
    ASSERT_HOLDS(rig.reply, "n249.gcode\"");
    ASSERT_LACKS(rig.reply, "estimated_time");
}

void test_a_list_that_does_not_fit_leaves_the_settings_out_first()
{
    Rig rig;
    const auto list = [&rig](int files) {
        for (int i = 0; i < files; ++i) {
            rig.card.files[std::string(20, 'n') + std::to_string(100 + i) + ".gcode"] = orca();
        }
        rig.call(Kind::List, "gcodes");
        while (rig.next()) {
        }
        rig.call(Kind::List, "gcodes");
    };
    list(40);
    ASSERT_HOLDS(rig.reply, "\"layer_height\"");
    list(80);
    ASSERT_LACKS(rig.reply, "\"layer_height\"");
    ASSERT_HOLDS(rig.reply, "\"estimated_time\":294,\"thumbnails\":[");
}

void test_the_metadata_of_a_file_is_read_when_asked()
{
    Rig rig;
    rig.card.folders.insert("dir");
    rig.card.files["dir/a.gcode"] = orca();
    rig.job = true; // the page asks for it as a job starts
    rig.call(Kind::Metadata, "gcodes/dir/a.gcode");
    ASSERT_HOLDS(rig.reply,
                 "{\"jsonrpc\":\"2.0\",\"id\":7,\"result\":{\"filename\":\"dir/a.gcode\","
                 "\"size\":");
    ASSERT_HOLDS(rig.reply, "\"estimated_time\":294,\"thumbnails\":[");
    TEST_ASSERT_EQUAL_STRING("", rig.notice);
    const int reads = rig.card.reads;
    rig.call(Kind::Metadata, "gcodes/dir/a.gcode");
    TEST_ASSERT_EQUAL(reads, rig.card.reads);
    rig.call(Kind::Metascan, "gcodes/dir/a.gcode");
    TEST_ASSERT_TRUE(rig.card.reads > reads);
    for (const char* bad : {"gcodes/none.gcode", "gcodes/dir", "gcodes/.x.gcode", "gcodes/../a"}) {
        rig.call(Kind::Metadata, bad);
        ASSERT_HOLDS(rig.reply, "\"error\":{\"code\":400");
    }
    // Without memory for the catalog the file is still told.
    rig.catalog.begin(nullptr, nullptr, 0);
    rig.call(Kind::Metadata, "gcodes/dir/a.gcode");
    ASSERT_HOLDS(rig.reply, "\"result\":{\"filename\":\"dir/a.gcode\"");
}

void test_a_picture_is_found_by_the_name_given()
{
    Rig rig;
    rig.card.folders.insert("my dir");
    rig.card.files["my dir/a.gcode"] = orca();
    rig.call(Kind::Metadata, "gcodes/my dir/a.gcode");
    const char* name = std::strstr(rig.reply, ".thumbs/");
    TEST_ASSERT_NOT_NULL(name);
    const std::string given(name, std::strcspn(name, "\""));
    const std::string root = "/server/files/gcodes/my%20dir/";
    web::PicturePlace place;
    TEST_ASSERT_TRUE(web::isPicture((root + given).c_str()));
    TEST_ASSERT_TRUE(web::findPicture((root + given + "?timestamp=1").c_str(), rig.catalog, place));
    TEST_ASSERT_EQUAL_STRING("my dir/a.gcode", place.path);
    TEST_ASSERT_EQUAL(160, place.picture.width);
    // The file has no small one, no other file is known, and a file is not a picture.
    const std::string id = given.substr(8, given.find('l') - 8);
    for (const std::string& bad :
         {".thumbs/" + id + "s.png", ".thumbs/" + id + "x.png", ".thumbs/" + id + "l",
          std::string(".thumbs/999l.png"), std::string(".thumbs/"),
          std::string(".thumbs/99999999999999l.png")}) {
        TEST_ASSERT_FALSE_MESSAGE(web::findPicture((root + bad).c_str(), rig.catalog, place),
                                  bad.c_str());
    }
    TEST_ASSERT_FALSE(web::isPicture("/server/files/gcodes/my%20dir/a.gcode"));
    // A name of a file that is gone, or was written again, leads nowhere.
    rig.call(Kind::DeleteFile, "gcodes/my dir/a.gcode");
    TEST_ASSERT_FALSE(web::findPicture((root + given).c_str(), rig.catalog, place));
}

void test_what_moves_or_goes_is_forgotten()
{
    Rig rig;
    const auto known = [&rig](const char* path) { return rig.catalog.enter(path, 4, 0)->known; };
    const auto fill = [&rig] {
        rig.catalog.begin(Rig::entries, rig.piece, sizeof rig.piece);
        rig.card.folders = {"d", "dd"};
        rig.card.files = {{"d/a.gcode", "G28\n"}, {"dd/b.gcode", "G28\n"}, {"c.gcode", "G28\n"}};
        for (const char* path : {"gcodes/d/a.gcode", "gcodes/dd/b.gcode", "gcodes/c.gcode"}) {
            rig.call(Kind::Metadata, path);
        }
    };
    fill();
    rig.call(Kind::DeleteDir, "gcodes/D"); // not there in this case, for the fake
    TEST_ASSERT_TRUE(known("d/a.gcode"));
    rig.call(Kind::DeleteDir, "gcodes/d");
    TEST_ASSERT_TRUE(known("dd/b.gcode")); // another folder, whose name starts the same
    TEST_ASSERT_TRUE(known("c.gcode"));
    TEST_ASSERT_FALSE(known("d/a.gcode"));
    fill();
    // Mainsail moves what it holds of a folder and asks for none of it: the names of the pictures
    // stay good.
    const uint32_t id = rig.catalog.enter("d/a.gcode", 4, 0)->id;
    rig.call(Kind::Move, "gcodes/d", "gcodes/longer");
    TEST_ASSERT_TRUE(known("longer/a.gcode"));
    TEST_ASSERT_TRUE(known("dd/b.gcode"));
    TEST_ASSERT_EQUAL_STRING("longer/a.gcode", rig.catalog.byId(id)->path);
    TEST_ASSERT_FALSE(known("d/a.gcode"));
    fill();
    rig.catalog.move("d", std::string(88, 'n').c_str()); // 88, a point and "a.gcode": 96
    TEST_ASSERT_TRUE(known("c.gcode"));
    TEST_ASSERT_NULL(rig.catalog.unknown());
    fill();
    rig.call(Kind::Move, "gcodes/c.gcode", "gcodes/d/c.gcode");
    TEST_ASSERT_TRUE(known("d/c.gcode"));
    TEST_ASSERT_FALSE(known("c.gcode"));
    fill();
    rig.catalog.drop("C.GCODE"); // the card takes no notice of the case
    TEST_ASSERT_FALSE(known("c.gcode"));
    TEST_ASSERT_TRUE(known("d/a.gcode"));
}

void test_a_file_that_was_not_read_is_tried_again()
{
    Rig rig;
    rig.card.files["a.gcode"] = orca();
    rig.card.fail_read = true;
    rig.call(Kind::List, "gcodes");
    TEST_ASSERT_TRUE(rig.next());
    TEST_ASSERT_EQUAL_STRING("", rig.notice);
    TEST_ASSERT_FALSE(rig.next()); // not in a loop: a card that is gone would keep the task busy
    rig.call(Kind::Metadata, "gcodes/a.gcode");
    ASSERT_HOLDS(rig.reply, "\"result\":{\"filename\":\"a.gcode\"");
    rig.card.fail_read = false;
    rig.call(Kind::List, "gcodes");
    TEST_ASSERT_TRUE(rig.next());
    ASSERT_HOLDS(rig.notice, "a.gcode");
}

void test_a_full_catalog_takes_no_more()
{
    Rig rig;
    for (size_t i = 0; i < web::Catalog::CAPACITY; ++i) {
        TEST_ASSERT_NOT_NULL(rig.catalog.enter((std::to_string(i) + ".gcode").c_str(), 1, 0));
    }
    rig.card.files["more.gcode"] = orca();
    rig.call(Kind::Metadata, "gcodes/more.gcode");
    ASSERT_HOLDS(rig.reply, "\"result\":{\"filename\":\"more.gcode\"");
    ASSERT_LACKS(rig.reply, "estimated_time");
    TEST_ASSERT_NOT_NULL(rig.catalog.enter("0.gcode", 2, 0)); // one that is there still changes
    rig.catalog.drop("0.gcode");
    TEST_ASSERT_NOT_NULL(rig.catalog.enter("more.GCO", 1, 0));
    TEST_ASSERT_NULL(rig.catalog.enter("a.txt", 1, 0));
    TEST_ASSERT_NULL(rig.catalog.enter("a.gcodes", 1, 0));
}

} // namespace

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_file_of_orca_says_its_time_and_picture);
    RUN_TEST(test_the_pieces_are_cut_anywhere);
    RUN_TEST(test_the_time_of_each_slicer);
    RUN_TEST(test_the_pictures_that_a_browser_shows_are_taken);
    RUN_TEST(test_a_picture_is_decoded_wherever_it_is_cut);
    RUN_TEST(test_a_list_says_what_was_read_and_opens_no_file);
    RUN_TEST(test_a_file_of_orca_says_its_settings);
    RUN_TEST(test_a_setting_that_cannot_be_told_is_left_out);
    RUN_TEST(test_a_text_is_utf8_wherever_it_is_cut);
    RUN_TEST(test_a_file_with_settings_alone_is_told_to_the_clients);
    RUN_TEST(test_a_list_that_does_not_fit_comes_with_the_names_alone);
    RUN_TEST(test_a_list_that_does_not_fit_leaves_the_settings_out_first);
    RUN_TEST(test_the_metadata_of_a_file_is_read_when_asked);
    RUN_TEST(test_a_picture_is_found_by_the_name_given);
    RUN_TEST(test_what_moves_or_goes_is_forgotten);
    RUN_TEST(test_a_file_that_was_not_read_is_tried_again);
    RUN_TEST(test_a_full_catalog_takes_no_more);
    return UNITY_END();
}
