// The main board's answer to a failed assertion (conventions §4): cut, record, halt.
#include <cstdint>

#include "esp_attr.h"
#include "esp_rom_sys.h"

#include "Platform.hpp"

namespace vertex::platform
{

RTC_NOINIT_ATTR AssertRecord assert_record;

} // namespace vertex::platform

// ISR-SAFE
extern "C" VERTEX_RAM_CODE [[noreturn]] void vertex_assert_failed(uint32_t id, const char*,
                                                                  uint32_t line)
{
    // TODO(#74): abort the step stream and trip the e-stop latch, once the root has them.
    vertex::platform::disableDriversNow();
    vertex::platform::assert_record = {vertex::platform::ASSERT_MAGIC, id, line};
    esp_rom_printf(DRAM_STR("!! assert %08x line %u\n"), static_cast<unsigned>(id),
                   static_cast<unsigned>(line));
    // The watchdogs stay on (rule 1), so the board resets after their timeout.
    for (;;) {
        __asm__ volatile("");
    }
}
