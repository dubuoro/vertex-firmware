#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::app
{

// "<head><number>: <tail>" into `out`, cut to fit and NUL-terminated.
inline void composeJobText(char* out, size_t capacity, const char* head, uint32_t number,
                           const char* tail)
{
    char digits[10];
    size_t count = 0;
    do {
        digits[count++] = static_cast<char>('0' + number % 10U);
        number /= 10U;
    } while (number != 0);
    size_t at = 0;
    const auto put = [&](char c) {
        if (at + 1U < capacity) {
            out[at++] = c;
        }
    };
    while (*head != '\0') {
        put(*head++);
    }
    while (count > 0) {
        put(digits[--count]);
    }
    put(':');
    put(' ');
    while (*tail != '\0') {
        put(*tail++);
    }
    out[at] = '\0';
}

} // namespace vertex::app
