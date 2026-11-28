#pragma once

// The registers of the independent watchdog for a timeout. No vendor header: the host tests it.
#include <cstdint>

namespace vertex::platform
{

struct IwdgSetting
{
    uint8_t prescaler; // IWDG_PR: the LSI divided by 4 << prescaler
    uint16_t reload;   // IWDG_RLR: counts less one
};

constexpr uint32_t LSI_KHZ = 32; // nominal, with a wide tolerance: the timeout is approximate
constexpr uint8_t IWDG_PRESCALER_LAST = 6;
constexpr uint32_t IWDG_COUNTS = 4096;

// The finest setting that waits at least `timeout_ms` of the nominal LSI. False for a zero timeout
// and for one beyond the longest, 32,768 ms.
constexpr bool iwdgSetting(uint32_t timeout_ms, IwdgSetting& out)
{
    for (uint8_t prescaler = 0; prescaler <= IWDG_PRESCALER_LAST; ++prescaler) {
        const uint32_t divider = 4U << prescaler;
        const uint64_t counts =
            (static_cast<uint64_t>(timeout_ms) * LSI_KHZ + divider - 1U) / divider;
        if (counts >= 1 && counts <= IWDG_COUNTS) {
            out = {prescaler, static_cast<uint16_t>(counts - 1U)};
            return true;
        }
    }
    return false;
}

} // namespace vertex::platform
