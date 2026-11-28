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
    // No interrupt runs in a halted board. The watchdog is hardware and still resets it.
    __asm__ volatile("cpsid i" ::: "memory");
    // The extruder driver only: the heater is not configured before phase 7.
    vertex::platform::disableExtruderNow();
    // Lit as in ESTOP: dark would read as a board that is well.
    vertex::platform::setStatusLedNow(true);
    vertex::platform::assert_record = {vertex::platform::ASSERT_MAGIC, id, line};
    // TODO(#93): whether to stay halted is not decided. Once the state task has started the
    // watchdog (rule 1) the board resets after its timeout; before that it stays here.
    for (;;) {
        __asm__ volatile("");
    }
}
