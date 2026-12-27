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

// What the slicer says of its file.
struct Metadata
{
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
    // Any part of it, for the estimate alone. False once it is found.
    bool tail(const uint8_t* data, size_t length) { return feed(data, length, false); }

  private:
    bool feed(const uint8_t* data, size_t length, bool head);
    bool comment(bool head);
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
