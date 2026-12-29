#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/hal/ICardStore.hpp"

namespace vertex::web
{

// A picture that the slicer wrote into the comments of a file, in base64.
struct Picture
{
    uint32_t offset = 0; // of its first line in the file
    uint32_t length = 0; // of its lines, 0 when there is none
    uint32_t bytes = 0;  // once decoded
    uint16_t width = 0;
    uint16_t height = 0;
    bool jpg = false; // PNG otherwise
};

// A line that the slicer writes, by its start, and the name that Moonraker gives to its value.
struct Setting
{
    const char* key;
    const char* name;
};

// In the words of OrcaSlicer. PrusaSlicer shares those of the end of the file.
inline constexpr Setting NUMBERS[] = {
    {"max_z_height: ", "object_height"},
    {"total layer number: ", "layer_count"},
    {"layer_height = ", "layer_height"},
    {"first_layer_height = ", "first_layer_height"},
    {"nozzle_diameter = ", "nozzle_diameter"},
    {"first_layer_temperature = ", "first_layer_extr_temp"},
    {"first_layer_bed_temperature = ", "first_layer_bed_temp"},
    {"chamber_temperature = ", "chamber_temp"},
    {"filament used [mm] = ", "filament_total"},
    {"total filament used [g] = ", "filament_weight_total"},
};
inline constexpr Setting TEXTS[] = {
    {"filament_settings_id = ", "filament_name"},
    {"filament_type = ", "filament_type"},
};
constexpr size_t NUMBER_COUNT = sizeof NUMBERS / sizeof NUMBERS[0];
constexpr size_t TEXT_COUNT = sizeof TEXTS / sizeof TEXTS[0];

// What the slicer says of its file. A number of 0 and an empty text were not said.
struct Metadata
{
    bool found = false; // any of what follows
    float numbers[NUMBER_COUNT] = {};
    char texts[TEXT_COUNT][48] = {}; // UTF-8, cut at a character
    char colour[8] = {};             // of the filament, #RRGGBB
    char slicer[24] = {};
    char version[24] = {};
    uint32_t estimate_s = 0; // 0 when it says none
    Picture small;           // 30 to 64 pixels a side, the icon of Mainsail
    Picture large;           // 128 pixels wide or more, or what there is over an icon
};

// Reads the lines of a file, given in pieces of any size, for what the slicer says in them.
class MetadataReader
{
  public:
    explicit MetadataReader(Metadata& out) : out_(out) {}

    // The start of the file. False once its first command is reached.
    bool head(const uint8_t* data, size_t length) { return feed(data, length, true); }
    // Any part of it, for all but the pictures.
    void tail(const uint8_t* data, size_t length) { (void)feed(data, length, false); }

  private:
    bool feed(const uint8_t* data, size_t length, bool head);
    void comment(bool head);
    void setting(const char* text);
    void begin(const char* text);
    void close();

    Metadata& out_;
    char line_[96] = {}; // the start of one; what follows is of no interest
    size_t held_ = 0;
    uint32_t digits_ = 0; // of base64 in this line, all of it
    uint32_t offset_ = 0; // of what comes next
    uint32_t start_ = 0;  // of this line
    Picture picture_;
    uint32_t taken_ = 0;  // digits of the picture
    bool open_ = false;   // inside a picture
    bool wanted_ = false; // one that a browser shows
};

// Reads the head and the tail of the file at `path`, by `piece` of `capacity` bytes. False when the
// card fails.
bool readMetadata(hal::ICardStore& card, const char* path, uint32_t size, uint8_t* piece,
                  size_t capacity, Metadata& out);

// The base64 of a picture, with the marks of its lines, given in pieces of any size.
class PictureReader
{
  public:
    // `out` may be `data`: what is written is never ahead of what is read. False on a character
    // that is neither.
    bool decode(const uint8_t* data, size_t length, uint8_t* out, size_t& made);

  private:
    uint32_t bits_ = 0;
    uint8_t held_ = 0; // bits of bits_ not yet written
};

} // namespace vertex::web
