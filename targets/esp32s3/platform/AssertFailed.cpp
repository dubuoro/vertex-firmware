// The main board's answer to a failed assertion (conventions §4): cut, record, halt.
#include <cstdint>

#include "esp_attr.h"
#include "esp_rom_sys.h"
// IDF's low-level watchdog header trips -Wconversion in its inline functions; off for it only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include "hal/wdt_hal.h"

#include "soc/timer_group_struct.h"
#pragma GCC diagnostic pop

#include "Platform.hpp"
#include "StepOutput.hpp"

namespace vertex::platform
{

RTC_NOINIT_ATTR AssertRecord assert_record;

namespace
{

core::EstopLatch* assert_latch = nullptr;
StepOutput* assert_steps = nullptr;

// The task watchdog and the interrupt watchdog are the timer-group watchdogs, fed here by register
// writes because the assertion may come from an interrupt, where no task can feed them. They stay
// on (rule 1); this loop is what feeds them.
// ISR-SAFE
VERTEX_RAM_CODE __attribute__((flatten)) void feed(wdt_hal_context_t& wdt)
{
    wdt_hal_write_protect_disable(&wdt);
    wdt_hal_feed(&wdt);
    wdt_hal_write_protect_enable(&wdt);
}

// ISR-SAFE
VERTEX_RAM_CODE __attribute__((flatten)) void feedHardwareWatchdogs()
{
    wdt_hal_context_t task_wdt{};
    task_wdt.inst = WDT_MWDT0;
    task_wdt.mwdt_dev = &TIMERG0;
    wdt_hal_context_t interrupt_wdt{};
    interrupt_wdt.inst = WDT_MWDT1;
    interrupt_wdt.mwdt_dev = &TIMERG1;
    feed(task_wdt);
    feed(interrupt_wdt);
}

} // namespace

void setAssertTargets(core::EstopLatch& latch, StepOutput& steps)
{
    assert_latch = &latch;
    assert_steps = &steps;
}

// ISR-SAFE
VERTEX_RAM_CODE __attribute__((flatten)) void cutOutputsNow(core::EstopReason reason)
{
    disableDriversNow();
    bedHeaterOffNow();
    if (assert_latch != nullptr) {
        assert_latch->trip(reason);
    }
    if (assert_steps != nullptr) {
        assert_steps->abort();
    }
}

} // namespace vertex::platform

// The task watchdog expired: the state task or an idle task did not run for the timeout. The
// outputs are cut here, in its interrupt, because the panic and the reset after it leave
// DRIVER_ENABLE floating for about 0.95 s (#26). The panic follows.
// ISR-SAFE
extern "C" VERTEX_RAM_CODE __attribute__((flatten)) void esp_task_wdt_isr_user_handler()
{
    vertex::platform::cutOutputsNow(vertex::core::EstopReason::Watchdog);
}

// No frame goes to the toolhead from here: it has its own protection (CLAUDE.md rule 3).
// ISR-SAFE
extern "C" VERTEX_RAM_CODE __attribute__((flatten)) [[noreturn]] void
vertex_assert_failed(uint32_t id, const char*, uint32_t line)
{
    using namespace vertex::platform;
    disableDriversNow();
    bedHeaterOffNow();
    if (assert_latch != nullptr) {
        assert_latch->trip(vertex::core::EstopReason::Assert);
    }
    if (assert_steps != nullptr) {
        assert_steps->abort();
    }
    assert_record = {ASSERT_MAGIC, id, line};
    esp_rom_printf(DRAM_STR("!! assert %08x line %u\n"), static_cast<unsigned>(id),
                   static_cast<unsigned>(line));
    // Stays halted (ADR 0015): the reset that would end it floats DRIVER_ENABLE for about 0.95 s.
    for (;;) {
        feedHardwareWatchdogs();
    }
}
