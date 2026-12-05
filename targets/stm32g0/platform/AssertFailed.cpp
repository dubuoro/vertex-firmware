// The toolhead's answer to a failed assertion (conventions §4): cut, record, halt.
#include <cstdint>

#include "Platform.hpp"
#include "vertex/core/assertion.hpp"

namespace vertex::platform
{

__attribute__((section(".noinit"))) AssertRecord assert_record;

} // namespace vertex::platform

extern "C" [[noreturn]] void vertex_assert_failed(uint32_t id, const char*, uint32_t line)
{
    // No interrupt runs in a halted board. The watchdog stays on and the loop below feeds it.
    __asm__ volatile("cpsid i" ::: "memory");
    // The extruder driver only: the heater is not configured before phase 7.
    vertex::platform::disableExtruderNow();
    // Lit as in ESTOP: dark would read as a board that is well.
    vertex::platform::setStatusLedNow(true);
    vertex::platform::assert_record = {vertex::platform::ASSERT_MAGIC, id, line};
    // Stays halted, with the watchdog fed so that it does not reset the board (ADR 0015).
    for (;;) {
        vertex::platform::feedWatchdogNow();
    }
}
