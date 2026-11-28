#pragma once

#include <cstdint>

#include "vertex/core/State.hpp"
#include "vertex/core/Tick.hpp"

namespace vertex::toolhead
{

// Whether the status LED is lit, so that the state shows with no console and no probe (state §5):
// INIT blinks about once a second, ERROR about eight times, ESTOP stays lit, IDLE and ACTIVE are
// dark. A bit of the tick sets the half period: no division in the loop of the toolhead.
constexpr bool statusLedLit(core::TopState state, core::Tick now)
{
    switch (state) {
    case core::TopState::Init:
        return ((now.count() >> 20U) & 1U) == 0; // 0.52 s on, 0.52 s off
    case core::TopState::Error:
        return ((now.count() >> 17U) & 1U) == 0; // 66 ms on, 66 ms off
    case core::TopState::Estop:
        return true;
    case core::TopState::Idle:
    case core::TopState::Active:
        return false;
    }
    return false;
}

} // namespace vertex::toolhead
