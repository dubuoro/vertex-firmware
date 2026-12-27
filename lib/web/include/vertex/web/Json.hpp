#pragma once

#include <cstddef>
#include <cstdint>

#define JSMN_STRICT
#define JSMN_PARENT_LINKS
#define JSMN_HEADER
#include "third_party/jsmn.h"

namespace vertex::web
{

// One JSON text read in place into a fixed number of tokens. A value is named by its token; -1 is
// "not there", and every question about it answers no.
class Reader
{
  public:
    static constexpr int TOKENS = 128;

    // False for what is not one whole value or holds more than TOKENS of them. `text` must live as
    // long as the reader is asked.
    [[nodiscard]] bool parse(const char* text, size_t length);
    int root() const { return 0; }
    bool isObject(int value) const { return valid(value) && tokens_[value].type == JSMN_OBJECT; }
    bool isArray(int value) const { return valid(value) && tokens_[value].type == JSMN_ARRAY; }
    bool isString(int value) const { return valid(value) && tokens_[value].type == JSMN_STRING; }
    // The members of an object or the elements of an array.
    int size(int value) const { return valid(value) ? tokens_[value].size : 0; }
    int member(int object, const char* key) const;
    int element(int array, int index) const;
    // Whether the value is this text, compared as written (no unescaping).
    bool equals(int value, const char* text) const;
    // The text of the value as written, a string with its quotes.
    const char* raw(int value, size_t& length) const;
    // A string, unescaped and terminated; false when it is none, does not fit or holds a NUL. A
    // character outside ASCII given as \u is read as '?'.
    [[nodiscard]] bool string(int value, char* out, size_t capacity) const;

  private:
    bool valid(int value) const { return value >= 0 && value < count_; }

    const char* text_ = "";
    int count_ = 0;
    jsmntok_t tokens_[TOKENS]{};
};

// JSON written into a fixed buffer, always terminated. What does not fit is dropped and ok() turns
// false.
class Writer
{
  public:
    Writer(char* buffer, size_t capacity);

    void raw(const char* text);
    void raw(const char* text, size_t length);
    void text(const char* value); // quoted and escaped; a control character becomes a space
    void number(float value);     // three decimals, clamped to a million
    void integer(unsigned value) { wide(value); }
    void wide(uint64_t value);
    bool ok() const { return ok_; }
    size_t size() const { return size_; }
    const char* data() const { return buffer_; }

  private:
    void put(char c);

    char* buffer_;
    size_t capacity_;
    size_t size_ = 0;
    bool ok_ = true;
};

} // namespace vertex::web
