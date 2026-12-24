#pragma once

#include "vertex/core/State.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"

namespace vertex::toolhead
{

// The machine of the toolhead (state §5): the same top-level states as the main board, and a table
// of its own, so that the toolhead protects itself without anything of the main board (non-
// negotiable 3). `start` is the beginning of an extruder run and `done` its end. A host test
// compares the rows that matter for safety with those of the main board.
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

// Rows are states and columns events, in the order of the enums.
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

// Entering the bootloader resets the board: not during a run, which it would lose (#95).
constexpr bool mayEnterBootloader(core::TopState state)
{
    return state != core::TopState::Active;
}

// Three SYNC periods of 100 ms, 2 MHz ticks. Without a run the SYNC is the only periodic frame, so
// the timeout is a multiple of it (state §5, #26).
inline constexpr core::Ticks HEATER_LINK_TIMEOUT(600'000);
inline constexpr core::Ticks MAP_AGE(2'000'000); // 1 s: ten SYNC periods

// With the heater on and the link down for at least the timeout, the toolhead cuts the heater and
// raises `estop` by itself (state §5). A heater that is off needs nothing from the link.
constexpr bool mustCutHeater(core::HeaterState heater, core::LinkState link, core::Ticks down_for,
                             core::Ticks timeout)
{
    return heater != core::HeaterState::Off && link == core::LinkState::Down &&
           !(down_for < timeout);
}

} // namespace vertex::toolhead
