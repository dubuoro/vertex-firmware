#pragma once

#include "vertex/core/State.hpp"
#include "vertex/core/Status.hpp"

namespace vertex::app
{

namespace detail
{

struct Cell
{
    core::TopState to;
    bool accepted;
};

constexpr Cell go(core::TopState to)
{
    return {to, true};
}
constexpr Cell NO = {core::TopState::Init, false};

// Rows are states and columns events, in the order of the enums: the table of state §3.
constexpr Cell TABLE[core::TOP_STATE_COUNT][core::EVENT_COUNT] = {
    // init_ok, init_fail, start, done, fault, clear, estop
    {go(core::TopState::Idle), go(core::TopState::Error), NO, NO, NO, NO,
     go(core::TopState::Estop)},
    {NO, NO, go(core::TopState::Active), NO, go(core::TopState::Error), NO,
     go(core::TopState::Estop)},
    {NO, NO, NO, go(core::TopState::Idle), go(core::TopState::Error), NO,
     go(core::TopState::Estop)},
    {NO, NO, NO, NO, NO, go(core::TopState::Idle), go(core::TopState::Estop)},
    {NO, NO, NO, NO, NO, NO, go(core::TopState::Estop)},
};

} // namespace detail

// Returns Ok and the next state, or Rejected and leaves `out` untouched.
[[nodiscard]] constexpr core::Status transition(core::TopState from, core::Event event,
                                                core::TopState& out)
{
    const detail::Cell& cell =
        detail::TABLE[static_cast<uint8_t>(from)][static_cast<uint8_t>(event)];
    if (!cell.accepted) {
        return core::Status::Rejected;
    }
    out = cell.to;
    return core::Status::Ok;
}

// The facet invariants of state §2 that a snapshot can show.
constexpr bool invariantsHold(core::TopState state, const core::Facets& facets)
{
    if (facets.activity != core::Activity::None && state != core::TopState::Active) {
        return false;
    }
    if (state == core::TopState::Estop &&
        (facets.homed_mask != 0 || facets.job != core::JobState::None)) {
        return false;
    }
    int autotuning = 0;
    for (const core::HeaterState heater : facets.heaters) {
        autotuning += heater == core::HeaterState::Autotuning ? 1 : 0;
    }
    return autotuning == 0 || (autotuning == 1 && facets.job == core::JobState::None);
}

} // namespace vertex::app
