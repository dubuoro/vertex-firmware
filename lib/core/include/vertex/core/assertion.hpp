#pragma once

#include <cstdint>

// Assertions (conventions §4). A failure calls vertex_assert_failed, which each image defines in
// targets/<image>/platform/: cut the hardware, record, halt. It is declared and not defined here
// so core stays free of vendor code and an image that forgets it fails to link.
// Not for the step interrupt or a per-step loop; check at the producer instead.
extern "C" [[noreturn]] void vertex_assert_failed(uint32_t id, const char* file, uint32_t line);

namespace vertex::core
{

// Call-site id from the file and line, computed at compile time. Only the id is stored on the
// device in release: the file name would cost flash on the 128 KB toolhead.
constexpr uint32_t assertId(const char* file, uint32_t line)
{
    uint32_t hash = 2166136261u; // FNV-1a
    for (; *file != '\0'; ++file) {
        hash = (hash ^ static_cast<uint8_t>(*file)) * 16777619u;
    }
    return (hash ^ line) * 16777619u;
}

} // namespace vertex::core

#ifdef NDEBUG
#    define VERTEX_ASSERT_FILE_ nullptr
#else
#    define VERTEX_ASSERT_FILE_ __FILE__
#endif

#define VERTEX_ALWAYS_ASSERT(cond)                                                                 \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            constexpr uint32_t vertex_assert_id_ = ::vertex::core::assertId(__FILE__, __LINE__);   \
            vertex_assert_failed(vertex_assert_id_, VERTEX_ASSERT_FILE_, __LINE__);                \
        }                                                                                          \
    } while (false)

#ifdef NDEBUG
#    define VERTEX_ASSERT(cond) static_cast<void>(0)
#else
#    define VERTEX_ASSERT(cond) VERTEX_ALWAYS_ASSERT(cond)
#endif
