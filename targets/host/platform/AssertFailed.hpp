#pragma once

// The host's answer to a failed assertion (conventions §4): there is no hardware to cut, so it
// reports where and stops. Include it from exactly one translation unit of a program; a test that
// needs to see an assertion fire defines its own hook instead.
#include <cstdint>
#include <cstdio>
#include <cstdlib>

extern "C" [[noreturn]] inline void vertex_assert_failed(uint32_t id, const char* file,
                                                         uint32_t line)
{
    std::fprintf(stderr, "assertion %08x failed at %s:%u\n", static_cast<unsigned>(id),
                 file != nullptr ? file : "?", static_cast<unsigned>(line));
    std::abort();
}
