#include "vertex/web/Metadata.hpp"

#include <cstring>

namespace vertex::web
{

namespace
{

constexpr uint32_t HEAD = 262144; // the pictures of a slicer, some of them large
constexpr uint32_t TAIL = 65536;  // the estimate and the settings take 22 KB in OrcaSlicer

// The value of a digit of base64, -1 when it is none.
int digitOf(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return c - 'A';
    }
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 26;
    }
    if (c >= '0' && c <= '9') {
        return c - '0' + 52;
    }
    return c == '+' ? 62 : (c == '/' ? 63 : -1);
}

// `text` past `start`, null when it does not start so.
const char* after(const char* text, const char* start)
{
    const size_t length = std::strlen(start);
    return std::strncmp(text, start, length) == 0 ? text + length : nullptr;
}

// Moves past a number of at most `limit`, a larger one being 0.
uint32_t number(const char*& p, uint32_t limit)
{
    uint64_t value = 0;
    for (; *p >= '0' && *p <= '9'; ++p) {
        value = value > limit ? value : value * 10 + static_cast<uint64_t>(*p - '0');
    }
    return value > limit ? 0 : static_cast<uint32_t>(value);
}

// "1d 2h 3m 4s", with what is 0 left out.
uint32_t duration(const char* p)
{
    constexpr uint32_t MOST = 10000;
    uint32_t total = 0;
    while (*p >= '0' && *p <= '9') {
        const uint32_t value = number(p, MOST);
        const uint32_t unit = *p == 'd' ? 86400 : (*p == 'h' ? 3600 : (*p == 'm' ? 60 : 1));
        total += value * unit;
        p += *p == '\0' ? 0 : 1;
        p += *p == ' ' ? 1 : 0;
    }
    return total;
}

// The number at `p`, 0 when there is none or it is a percentage.
// shortcut: of a list, one value for each extruder, the first; the machine has one extruder.
float decimal(const char* p)
{
    float value = static_cast<float>(number(p, 1'000'000));
    if (*p == '.') {
        ++p;
        for (float place = 0.1F; *p >= '0' && *p <= '9'; ++p, place *= 0.1F) {
            value += place * static_cast<float>(*p - '0');
        }
    }
    return *p == '%' ? 0.0F : value;
}

// The bytes of the UTF-8 character at `p`, 0 when it is none.
size_t characterAt(const char* p)
{
    const auto lead = static_cast<uint8_t>(*p);
    const size_t length = lead < 0x80U                     ? 1
                          : lead >= 0xC2U && lead <= 0xDFU ? 2
                          : lead >= 0xE0U && lead <= 0xEFU ? 3
                          : lead >= 0xF0U && lead <= 0xF4U ? 4
                                                           : 0;
    for (size_t i = 1; i < length; ++i) {
        if ((static_cast<uint8_t>(p[i]) & 0xC0U) != 0x80U) {
            return 0;
        }
    }
    const auto next = static_cast<uint8_t>(length > 1 ? p[1] : 0);
    const bool overlong = (lead == 0xE0U && next < 0xA0U) || (lead == 0xF0U && next < 0x90U);
    const bool outside = (lead == 0xEDU && next > 0x9FU) || (lead == 0xF4U && next > 0x8FU);
    return overlong || outside ? 0 : length;
}

// Copies the text at `p`, the first of a list, up to one of `ends` or between its quotes. What is
// not UTF-8 becomes '?', as a browser closes the connection at it.
void copyText(char* out, size_t capacity, const char* p, const char* ends)
{
    if (*p == '"') {
        ++p;
        ends = "\"";
    }
    size_t made = 0;
    while (*p != '\0' && std::strchr(ends, *p) == nullptr) {
        const size_t length = characterAt(p);
        const size_t taken = length == 0 ? 1 : length;
        if (made + taken >= capacity) {
            break;
        }
        std::memcpy(out + made, length == 0 ? "?" : p, taken);
        made += taken;
        p += taken;
    }
    out[made] = '\0';
}

} // namespace

bool MetadataReader::feed(const uint8_t* data, size_t length, bool head)
{
    for (size_t i = 0; i < length; ++i) {
        const char c = static_cast<char>(data[i]);
        ++offset_;
        if (c != '\n') {
            digits_ += digitOf(c) >= 0 ? 1U : 0U;
            if (held_ + 1 < sizeof line_ && c != '\r') {
                line_[held_++] = c;
            }
            continue;
        }
        line_[held_] = '\0';
        const bool command = line_[0] != '\0' && line_[0] != ';';
        if (line_[0] == ';') {
            comment(head);
        }
        held_ = 0;
        digits_ = 0;
        start_ = offset_;
        if (command && head) {
            return false;
        }
    }
    return true;
}

void MetadataReader::comment(bool head)
{
    const char* text = line_ + 1;
    text += *text == ' ' ? 1 : 0;
    const char* mark = head ? after(text, "thumbnail") : nullptr;
    if (open_) {
        if (mark != nullptr && std::strstr(mark, " end") != nullptr) {
            close();
        } else {
            taken_ += digits_;
        }
        return;
    }
    if (mark != nullptr) {
        begin(mark);
        return;
    }
    if (out_.estimate_s == 0) {
        const char* time = after(text, "estimated printing time (normal mode) = ");
        const char* cura = after(text, "TIME:");
        out_.estimate_s =
            time != nullptr ? duration(time) : (cura != nullptr ? number(cura, 100'000'000) : 0);
        out_.found = out_.found || out_.estimate_s != 0;
    }
    setting(text);
}

// The first that a file says of anything is kept.
void MetadataReader::setting(const char* text)
{
    for (size_t i = 0; i < NUMBER_COUNT; ++i) {
        const char* value = after(text, NUMBERS[i].key);
        if (value != nullptr && out_.numbers[i] == 0.0F) {
            out_.numbers[i] = decimal(value);
            out_.found = out_.found || out_.numbers[i] != 0.0F;
        }
    }
    const auto keep = [&](char* out, size_t capacity, const char* key, const char* ends) {
        const char* value = after(text, key);
        if (value != nullptr && out[0] == '\0') {
            copyText(out, capacity, value, ends);
            out_.found = out_.found || out[0] != '\0';
        }
    };
    for (size_t i = 0; i < TEXT_COUNT; ++i) {
        keep(out_.texts[i], sizeof out_.texts[i], TEXTS[i].key, ";");
    }
    keep(out_.colour, sizeof out_.colour, "filament_colour = ", ";");
    const char* version = after(text, "generated by ");
    version = version != nullptr ? std::strchr(version, ' ') : nullptr;
    if (version != nullptr && out_.slicer[0] == '\0') {
        copyText(out_.version, sizeof out_.version, version + 1, " ");
    }
    keep(out_.slicer, sizeof out_.slicer, "generated by ", " ");
}

// " begin 160x120 1880", "_JPG begin ..." or "_QOI begin ...".
void MetadataReader::begin(const char* text)
{
    const char* size = std::strstr(text, " begin ");
    if (size == nullptr) {
        return;
    }
    picture_ = {};
    picture_.jpg = after(text, "_JPG ") != nullptr;
    wanted_ = picture_.jpg || *text == ' ' || after(text, "_PNG ") != nullptr;
    size += 7;
    picture_.width = static_cast<uint16_t>(number(size, 10000));
    size += *size == 'x' ? 1 : 0;
    picture_.height = static_cast<uint16_t>(number(size, 10000));
    picture_.offset = offset_;
    taken_ = 0;
    open_ = true;
}

void MetadataReader::close()
{
    open_ = false;
    picture_.length = start_ - picture_.offset;
    picture_.bytes = taken_ / 4 * 3 + (taken_ % 4 == 0 ? 0 : taken_ % 4 - 1);
    if (!wanted_ || picture_.bytes == 0 || picture_.width < 30 || picture_.height < 30) {
        return;
    }
    const bool icon = picture_.width <= 64 && picture_.height <= 64;
    Picture& place = icon ? out_.small : out_.large;
    if (place.length == 0 || (!icon && place.width < 128 && picture_.width >= 128)) {
        place = picture_;
        out_.found = true;
    }
}

bool readMetadata(hal::ICardStore& card, const char* path, uint32_t size, uint8_t* piece,
                  size_t capacity, Metadata& out)
{
    out = {};
    const auto read = [&](uint32_t from, uint32_t limit, bool head) {
        MetadataReader reader(out);
        size_t got = 0;
        for (uint32_t at = from; at < limit; at += static_cast<uint32_t>(got)) {
            const uint32_t left = limit - at;
            if (card.readAt(path, at, piece, left < capacity ? left : capacity, got) !=
                core::Status::Ok) {
                return false;
            }
            if (got == 0 || (head && !reader.head(piece, got))) {
                break;
            }
            if (!head) {
                reader.tail(piece, got);
            }
        }
        return true;
    };
    return read(0, size < HEAD ? size : HEAD, true) &&
           read(size < TAIL ? 0 : size - TAIL, size, false);
}

bool PictureReader::decode(const uint8_t* data, size_t length, uint8_t* out, size_t& made)
{
    made = 0;
    for (size_t i = 0; i < length; ++i) {
        const char c = static_cast<char>(data[i]);
        const int digit = digitOf(c);
        if (digit < 0) {
            if (std::strchr("; =\r\n", c) == nullptr || c == '\0') {
                return false;
            }
            continue;
        }
        bits_ = (bits_ << 6U) | static_cast<uint32_t>(digit);
        held_ = static_cast<uint8_t>(held_ + 6U);
        if (held_ >= 8) {
            held_ = static_cast<uint8_t>(held_ - 8U);
            out[made++] = static_cast<uint8_t>(bits_ >> held_);
        }
    }
    return true;
}

} // namespace vertex::web
