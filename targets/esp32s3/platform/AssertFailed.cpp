// The main board's answer to a failed assertion (conventions §4): cut, record, halt.
#include <cstdint>

#include "esp_attr.h"
#include "esp_rom_sys.h"

#include "Platform.hpp"
#include "StepOutput.hpp"

namespace vertex::platform
{

RTC_NOINIT_ATTR AssertRecord assert_record;

namespace
{

core::EstopLatch* assert_latch = nullptr;
StepOutput* assert_steps = nullptr;

} // namespace

void setAssertTargets(core::EstopLatch& latch, StepOutput& steps)
{
    assert_latch = &latch;
    assert_steps = &steps;
}

} // namespace vertex::platform

// No frame goes to the toolhead from here: it has its own protection (CLAUDE.md rule 3).
// ISR-SAFE
extern "C" VERTEX_RAM_CODE __attribute__((flatten)) [[noreturn]] void
vertex_assert_failed(uint32_t id, const char*, uint32_t line)
{
    using namespace vertex::platform;
    disableDriversNow();
    if (assert_latch != nullptr) {
        assert_latch->trip(vertex::core::EstopReason::Assert);
    }
    if (assert_steps != nullptr) {
        assert_steps->abort();
    }
    assert_record = {ASSERT_MAGIC, id, line};
    esp_rom_printf(DRAM_STR("!! assert %08x line %u\n"), static_cast<unsigned>(id),
                   static_cast<unsigned>(line));
    // TODO(#93): whether to stay halted is not decided. The watchdogs stay on (rule 1), so the
    // board resets after their timeout.
    for (;;) {
        __asm__ volatile("");
    }
}
