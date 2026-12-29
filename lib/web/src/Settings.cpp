#include "vertex/web/Settings.hpp"

#include <cstring>

namespace vertex::web
{
namespace
{

size_t blank(const char* text, size_t length, size_t at)
{
    while (at < length &&
           (text[at] == ' ' || text[at] == '\t' || text[at] == '\r' || text[at] == '\n')) {
        ++at;
    }
    return at;
}

// Past the string that starts at `at`; 0 when it does not end.
size_t string(const char* text, size_t length, size_t at)
{
    for (size_t i = at + 1; i < length; ++i) {
        if (text[i] == '\\') {
            ++i;
        } else if (text[i] == '"') {
            return i + 1;
        }
    }
    return 0;
}

// Past the value that starts at `at`; 0 when there is none or it does not end. The kinds of the
// brackets are not matched: what was stored came whole from a parser.
size_t value(const char* text, size_t length, size_t at)
{
    if (at >= length) {
        return 0;
    }
    if (text[at] == '"') {
        return string(text, length, at);
    }
    size_t depth = 0;
    for (size_t i = at; i < length; ++i) {
        const char c = text[i];
        if (c == '"') {
            i = string(text, length, i);
            if (i == 0) {
                return 0;
            }
            --i;
        } else if (c == '{' || c == '[') {
            ++depth;
        } else if (c == '}' || c == ']') {
            if (depth == 0) {
                return i == at ? 0 : i;
            }
            if (--depth == 0) {
                return i + 1;
            }
        } else if (depth == 0 && (c == ',' || c == ' ' || c == '\r' || c == '\n')) {
            return i == at ? 0 : i;
        }
    }
    return 0;
}

struct Member
{
    size_t key;   // its quote
    size_t start; // of the value
    size_t end;
};

// Reads the member at `at`, which is past '{' or ','; false when there is none or it is not one.
bool member(const char* text, size_t length, size_t at, Member& out)
{
    out.key = blank(text, length, at);
    if (out.key >= length || text[out.key] != '"') {
        return false;
    }
    const size_t colon = string(text, length, out.key);
    if (colon == 0) {
        return false;
    }
    const size_t past = blank(text, length, colon);
    if (past >= length || text[past] != ':') {
        return false;
    }
    out.start = blank(text, length, past + 1);
    out.end = value(text, length, out.start);
    return out.end != 0;
}

// Whether the text is one whole object, its members in order.
bool object(const char* text, size_t length)
{
    size_t at = blank(text, length, 0);
    const size_t end = at < length && text[at] == '{' ? value(text, length, at) : 0;
    if (end == 0 || blank(text, length, end) != length || text[end - 1] != '}') {
        return false;
    }
    at = blank(text, length, at + 1);
    if (at == end - 1) {
        return true;
    }
    Member found{};
    while (member(text, end, at, found)) {
        at = blank(text, end, found.end);
        if (at == end - 1) {
            return true;
        }
        if (text[at] != ',') {
            return false;
        }
        ++at;
    }
    return false;
}

// The member of the object at `from` whose key is the `size` bytes of `name`.
bool seek(const char* text, size_t length, size_t from, const char* name, size_t size, Member& out)
{
    for (size_t at = from + 1; member(text, length, at, out);) {
        if (string(text, length, out.key) - out.key == size + 2 &&
            std::memcmp(text + out.key + 1, name, size) == 0) {
            return true;
        }
        at = blank(text, length, out.end);
        if (at >= length || text[at] != ',') {
            break;
        }
        ++at;
    }
    return false;
}

// Whether a value from a client ends where it says: jsmn takes a bracket or a quote inside a
// primitive, which in the document would open it up and lead set() out of its buffer.
bool whole(const char* text, size_t length)
{
    if (length == 0) {
        return false;
    }
    if (text[0] == '"' || text[0] == '{' || text[0] == '[') {
        return value(text, length, 0) == length;
    }
    for (size_t i = 0; i < length; ++i) {
        if (static_cast<unsigned char>(text[i]) <= ' ' ||
            std::strchr("\"{}[],:", text[i]) != nullptr) {
            return false;
        }
    }
    return true;
}

size_t segment(const char* key)
{
    const char* dot = std::strchr(key, '.');
    return dot == nullptr ? std::strlen(key) : static_cast<size_t>(dot - key);
}

// Parts between points, none empty, none that would need an escape.
bool good(const char* key)
{
    char before = '.';
    size_t i = 0;
    for (; key[i] != '\0'; ++i) {
        const char c = key[i];
        if (i + 1 >= Settings::KEY || c == '"' || c == '\\' ||
            static_cast<unsigned char>(c) < 0x20 || (c == '.' && before == '.')) {
            return false;
        }
        before = c;
    }
    return before != '.';
}

} // namespace

Settings::Settings(char* document, size_t capacity, char* answer, size_t answer_capacity)
    : document_(document), capacity_(capacity), answer_(answer), answer_capacity_(answer_capacity)
{
    load("", 0);
}

void Settings::load(const char* text, size_t length)
{
    if (length <= capacity_ && object(text, length)) {
        std::memmove(document_, text, length);
        size_ = length;
    } else {
        std::memcpy(document_, "{}", 2);
        size_ = 2;
    }
}

const char* Settings::find(const char* key, size_t& length) const
{
    Member found{0, blank(document_, size_, 0), size_};
    while (*key != '\0') {
        const size_t part = segment(key);
        if (document_[found.start] != '{' ||
            !seek(document_, size_, found.start, key, part, found)) {
            length = 0;
            return nullptr;
        }
        key += part + (key[part] == '.' ? 1U : 0U);
    }
    length = found.end - found.start;
    return document_ + found.start;
}

bool Settings::set(const char* key, const char* value_text, size_t length)
{
    if (!good(key) || !whole(value_text, length)) {
        return false;
    }
    // What is put around the value, and what it takes the place of.
    char head[2 * KEY + 8];
    size_t head_size = 0;
    size_t tail = 0;
    const auto put = [&head, &head_size](const char* text, size_t size) {
        if (head_size + size > sizeof head) {
            return false;
        }
        std::memcpy(head + head_size, text, size);
        head_size += size;
        return true;
    };

    size_t at = blank(document_, size_, 0); // the object being looked into
    size_t from = 0;
    size_t until = 0;
    for (;;) {
        const size_t part = segment(key);
        const bool last = key[part] == '\0';
        Member found{};
        if (seek(document_, size_, at, key, part, found)) {
            if (!last && document_[found.start] == '{') {
                at = found.start;
                key += part + 1;
                continue;
            }
            from = found.start;
            until = found.end;
        } else {
            // Before the closing brace of the object, after a comma when it holds something.
            const size_t close = value(document_, size_, at) - 1;
            from = until = close;
            const bool empty = blank(document_, size_, at + 1) == close;
            if ((!empty && !put(",", 1)) || !put("\"", 1) || !put(key, part) || !put("\":", 2)) {
                return false;
            }
        }
        // The rest of the path is made of objects around the value.
        for (const char* rest = key + part; *rest != '\0';) {
            ++rest;
            const size_t next = segment(rest);
            if (!put("{\"", 2) || !put(rest, next) || !put("\":", 2)) {
                return false;
            }
            ++tail;
            rest += next;
        }
        break;
    }

    const size_t added = head_size + length + tail;
    const size_t size = size_ - (until - from) + added;
    if (size > capacity_) {
        return false;
    }
    std::memmove(document_ + from + added, document_ + until, size_ - until);
    std::memcpy(document_ + from, head, head_size);
    std::memcpy(document_ + from + head_size, value_text, length);
    std::memset(document_ + from + head_size + length, '}', tail);
    size_ = size;
    return true;
}

bool Settings::remove(const char* key)
{
    Member found{0, blank(document_, size_, 0), size_};
    size_t parent = 0;
    for (const char* rest = key;;) {
        const size_t part = segment(rest);
        parent = found.start;
        if (*rest == '\0' || document_[parent] != '{' ||
            !seek(document_, size_, parent, rest, part, found)) {
            return false;
        }
        if (rest[part] == '\0') {
            break;
        }
        rest += part + 1;
    }
    // With the comma after it, or else the one before.
    size_t from = found.key;
    size_t until = blank(document_, size_, found.end);
    if (document_[until] == ',') {
        ++until;
    } else {
        until = found.end;
        size_t before = from - 1;
        while (before > parent && document_[before] != ',') {
            --before;
        }
        from = before > parent ? before : from;
    }
    std::memmove(document_ + from, document_ + until, size_ - until);
    size_ -= until - from;
    return true;
}

} // namespace vertex::web
