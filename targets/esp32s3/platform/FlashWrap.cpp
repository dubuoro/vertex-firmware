// Link-time wrap of the ESP-IDF flash write and erase entry points (ADR 0014). Whatever reaches
// them, the gate or a component of ESP-IDF, takes the interlock first, so a write cannot run while
// the step stream does. The wrap does not reach a call inside the object file that defines the
// function, nor the ROM functions.
#include <atomic>

#include "esp_flash.h"
#include "esp_timer.h"

#include "Platform.hpp"
#include "vertex/core/FlashInterlock.hpp"
#include "vertex/core/assertion.hpp"

extern "C" {
esp_err_t __real_esp_flash_write(esp_flash_t*, const void*, uint32_t, uint32_t);
esp_err_t __real_esp_flash_write_encrypted(esp_flash_t*, uint32_t, const void*, uint32_t);
esp_err_t __real_esp_flash_erase_region(esp_flash_t*, uint32_t, uint32_t);
esp_err_t __real_esp_flash_erase_chip(esp_flash_t*);
}

namespace vertex::platform
{
namespace
{

// Null until the composition root hands the lock over: a write at boot passes.
std::atomic<core::FlashInterlock*> interlock{nullptr};
std::atomic<uint32_t> refused{0};
std::atomic<uint32_t> passed{0};
std::atomic<uint32_t> passed_at_ms{0};

// When a write is let through, to tell one of the boot from one made since.
void countPassed()
{
    passed.fetch_add(1, std::memory_order_relaxed);
    passed_at_ms.store(static_cast<uint32_t>(esp_timer_get_time() / 1000),
                       std::memory_order_relaxed);
}

// Claims the lock, runs `op`, releases. Refused during motion: counted, an error to the caller, and
// a development-build assertion, since a write that bypasses the gate is a bug.
template <typename Op>
esp_err_t guarded(Op op)
{
    core::FlashInterlock* lock = interlock.load(std::memory_order_acquire);
    if (lock == nullptr) {
        countPassed();
        return op();
    }
    if (lock->claimFlash() != core::Status::Ok) {
        refused.fetch_add(1, std::memory_order_relaxed);
        VERTEX_ASSERT(false);
        return ESP_ERR_NOT_ALLOWED;
    }
    countPassed();
    const esp_err_t result = op();
    lock->releaseFlash();
    return result;
}

} // namespace

void setFlashInterlock(core::FlashInterlock& lock)
{
    interlock.store(&lock, std::memory_order_release);
}

uint32_t flashWritesPassed()
{
    return passed.load(std::memory_order_relaxed);
}

uint32_t flashLastWriteMs()
{
    return passed_at_ms.load(std::memory_order_relaxed);
}

uint32_t flashWritesRefused()
{
    return refused.load(std::memory_order_relaxed);
}

} // namespace vertex::platform

extern "C" {
esp_err_t __wrap_esp_flash_write(esp_flash_t* chip, const void* buffer, uint32_t address,
                                 uint32_t length)
{
    return vertex::platform::guarded(
        [&] { return __real_esp_flash_write(chip, buffer, address, length); });
}

esp_err_t __wrap_esp_flash_write_encrypted(esp_flash_t* chip, uint32_t address, const void* buffer,
                                           uint32_t length)
{
    return vertex::platform::guarded(
        [&] { return __real_esp_flash_write_encrypted(chip, address, buffer, length); });
}

esp_err_t __wrap_esp_flash_erase_region(esp_flash_t* chip, uint32_t start, uint32_t length)
{
    return vertex::platform::guarded(
        [&] { return __real_esp_flash_erase_region(chip, start, length); });
}

esp_err_t __wrap_esp_flash_erase_chip(esp_flash_t* chip)
{
    return vertex::platform::guarded([&] { return __real_esp_flash_erase_chip(chip); });
}
}
