#pragma once

// Host-only trap for rule 5, no heap after initialisation (#36). It replaces the global
// operator new and delete of the test program, so include it from exactly one translation unit
// of a test (the standard forbids inline replacements). A test arms it once the composition
// root has finished and asserts violations() is 0 at the end. Not covered: malloc called
// directly and over-aligned new, which do not go through these operators.
#include <cstdint>
#include <cstdlib>
#include <new>

namespace heap_trap
{

inline bool g_armed = false;
inline uint32_t g_violations = 0;

inline void arm()
{
    g_armed = true;
}
inline void disarm()
{
    g_armed = false;
}
inline uint32_t violations()
{
    return g_violations;
}
inline void reset()
{
    g_armed = false;
    g_violations = 0;
}

} // namespace heap_trap

void* operator new(std::size_t size)
{
    if (heap_trap::g_armed) {
        ++heap_trap::g_violations;
    }
    if (void* p = std::malloc(size != 0 ? size : 1)) {
        return p;
    }
    std::abort(); // no exceptions (rule 6): out of memory on the host is a test failure
}

void* operator new[](std::size_t size)
{
    return operator new(size);
}
void operator delete(void* p) noexcept
{
    std::free(p);
}
void operator delete[](void* p) noexcept
{
    std::free(p);
}
void operator delete(void* p, std::size_t) noexcept
{
    std::free(p);
}
void operator delete[](void* p, std::size_t) noexcept
{
    std::free(p);
}
