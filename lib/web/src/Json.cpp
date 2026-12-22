#include "vertex/web/Json.hpp"

#include <cstring>

namespace vertex::web
{

namespace
{

int hex(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    return (c | 0x20) - 'a' + 10; // jsmn has checked the digits
}

bool isBlank(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

} // namespace

bool Reader::parse(const char* text, size_t length)
{
    text_ = text;
    count_ = 0;
    jsmn_parser parser;
    jsmn_init(&parser);
    const int count = jsmn_parse(&parser, text, length, tokens_, TOKENS);
    if (count <= 0 || (tokens_[0].type != JSMN_OBJECT && tokens_[0].type != JSMN_ARRAY)) {
        return false;
    }
    // jsmn accepts a second value after the first.
    for (size_t i = static_cast<size_t>(tokens_[0].end); i < length; ++i) {
        if (!isBlank(text[i])) {
            return false;
        }
    }
    count_ = count;
    return true;
}

int Reader::member(int object, const char* key) const
{
    if (!isObject(object)) {
        return -1;
    }
    for (int i = object + 1; i < count_ && tokens_[i].start < tokens_[object].end; ++i) {
        if (tokens_[i].parent == object && tokens_[i].size == 1 && equals(i, key)) {
            return i + 1;
        }
    }
    return -1;
}

int Reader::element(int array, int index) const
{
    if (!isArray(array)) {
        return -1;
    }
    for (int i = array + 1; i < count_ && tokens_[i].start < tokens_[array].end; ++i) {
        if (tokens_[i].parent == array && index-- == 0) {
            return i;
        }
    }
    return -1;
}

bool Reader::equals(int value, const char* text) const
{
    if (!valid(value)) {
        return false;
    }
    const size_t length = static_cast<size_t>(tokens_[value].end - tokens_[value].start);
    return std::strlen(text) == length &&
           std::memcmp(text_ + tokens_[value].start, text, length) == 0;
}

const char* Reader::raw(int value, size_t& length) const
{
    length = 0;
    if (!valid(value)) {
        return "";
    }
    const int quote = tokens_[value].type == JSMN_STRING ? 1 : 0;
    length = static_cast<size_t>(tokens_[value].end - tokens_[value].start + 2 * quote);
    return text_ + tokens_[value].start - quote;
}

bool Reader::string(int value, char* out, size_t capacity) const
{
    if (!isString(value) || capacity == 0) {
        return false;
    }
    size_t size = 0;
    for (int i = tokens_[value].start; i < tokens_[value].end; ++i) {
        char c = text_[i];
        if (c == '\\') {
            c = text_[++i];
            if (c == 'n') {
                c = '\n';
            } else if (c == 't') {
                c = '\t';
            } else if (c == 'r') {
                c = '\r';
            } else if (c == 'b' || c == 'f') {
                c = ' ';
            } else if (c == 'u') {
                int code = 0;
                for (int digit = 0; digit < 4; ++digit) {
                    code = code * 16 + hex(text_[++i]);
                }
                if (code == 0) {
                    return false;
                }
                c = code < 0x80 ? static_cast<char>(code) : '?';
            }
        }
        if (size + 1 >= capacity) {
            return false;
        }
        out[size++] = c;
    }
    out[size] = '\0';
    return true;
}

Writer::Writer(char* buffer, size_t capacity) : buffer_(buffer), capacity_(capacity)
{
    buffer_[0] = '\0';
}

void Writer::put(char c)
{
    if (size_ + 1 >= capacity_) {
        ok_ = false;
        return;
    }
    buffer_[size_++] = c;
    buffer_[size_] = '\0';
}

void Writer::raw(const char* text)
{
    raw(text, std::strlen(text));
}

void Writer::raw(const char* text, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        put(text[i]);
    }
}

void Writer::text(const char* value)
{
    put('"');
    for (; *value != '\0'; ++value) {
        const char c = *value;
        if (c == '"' || c == '\\') {
            put('\\');
            put(c);
        } else if (c == '\n') {
            put('\\');
            put('n');
        } else {
            put(static_cast<unsigned char>(c) < 0x20U ? ' ' : c);
        }
    }
    put('"');
}

void Writer::integer(unsigned value)
{
    char digits[10];
    int count = 0;
    do {
        digits[count++] = static_cast<char>('0' + value % 10U);
        value /= 10U;
    } while (value != 0);
    while (count > 0) {
        put(digits[--count]);
    }
}

// By hand: a float given to printf is promoted to double.
void Writer::number(float value)
{
    float magnitude = value < 0.0F ? -value : value;
    magnitude = magnitude < 1.0e6F ? magnitude : 1.0e6F;
    const unsigned thousandths = static_cast<unsigned>(magnitude * 1000.0F + 0.5F);
    if (value < 0.0F && thousandths != 0) {
        put('-');
    }
    integer(thousandths / 1000U);
    put('.');
    put(static_cast<char>('0' + thousandths / 100U % 10U));
    put(static_cast<char>('0' + thousandths / 10U % 10U));
    put(static_cast<char>('0' + thousandths % 10U));
}

} // namespace vertex::web
