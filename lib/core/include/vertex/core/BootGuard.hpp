#pragma once

// Leaves out, for one boot, a step of the boot that did not return: an abort() inside it would
// otherwise reset the board for ever. The mark lives in memory that a reset keeps.
#include <cstdint>

namespace vertex::core
{

constexpr uint32_t BOOT_GUARD_ARMED = 0x56544247;

// True when the step may run. False once, at the boot after one that was reset inside it.
inline bool enterGuarded(uint32_t& mark)
{
    if (mark == BOOT_GUARD_ARMED) {
        mark = 0;
        return false;
    }
    mark = BOOT_GUARD_ARMED;
    return true;
}

inline void leaveGuarded(uint32_t& mark)
{
    mark = 0;
}

} // namespace vertex::core
