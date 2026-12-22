#include "vertex/web/Files.hpp"

#include <cstring>

namespace vertex::web
{

namespace
{

constexpr size_t HEADER = 16;
constexpr size_t ENTRY = 128;
constexpr size_t PATH = 84; // the field of the path, then that of the content type
constexpr size_t TYPE = 28;
constexpr size_t OFFSET = PATH + TYPE;
constexpr uint32_t VERSION = 1;

uint32_t word(const uint8_t* at)
{
    return uint32_t{at[0]} | uint32_t{at[1]} << 8 | uint32_t{at[2]} << 16 | uint32_t{at[3]} << 24;
}

} // namespace

bool Files::open(const uint8_t* image, size_t size)
{
    count_ = 0;
    if (size < HEADER || std::memcmp(image, "VWWW", 4) != 0 || word(image + 4) != VERSION) {
        return false;
    }
    const uint32_t count = word(image + 8);
    if (count > (size - HEADER) / ENTRY) {
        return false;
    }
    for (uint32_t i = 0; i < count; ++i) {
        const uint8_t* entry = image + HEADER + i * ENTRY;
        const uint32_t offset = word(entry + OFFSET);
        if (std::memchr(entry, 0, PATH) == nullptr ||
            std::memchr(entry + PATH, 0, TYPE) == nullptr || offset > size ||
            word(entry + OFFSET + 4) > size - offset) {
            return false;
        }
    }
    image_ = image;
    count_ = count;
    return true;
}

bool Files::lookUp(const char* path, size_t length, File& out) const
{
    for (uint32_t i = 0; i < count_; ++i) {
        const uint8_t* entry = image_ + HEADER + i * ENTRY;
        const char* name = reinterpret_cast<const char*>(entry);
        if (std::strlen(name) != length || std::memcmp(name, path, length) != 0) {
            continue;
        }
        out.data = image_ + word(entry + OFFSET);
        out.size = word(entry + OFFSET + 4);
        out.type = name + PATH;
        out.immutable = std::strncmp(name, "/assets/", 8) == 0;
        return true;
    }
    return false;
}

bool Files::find(const char* path, File& out) const
{
    if (path[0] != '/') {
        return false;
    }
    const size_t length = std::strcspn(path, "?");
    if (length > 1 && lookUp(path, length, out)) {
        return true;
    }
    size_t last = length;
    while (path[last - 1] != '/') {
        --last;
    }
    if (std::memchr(path + last, '.', length - last) != nullptr) {
        return false;
    }
    return lookUp("/index.html", 11, out);
}

} // namespace vertex::web
