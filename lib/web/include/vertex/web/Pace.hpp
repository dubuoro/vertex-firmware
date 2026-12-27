#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Tick.hpp"

namespace vertex::web
{

// How fast a file goes to or from the card: slow enough for core 0, fast enough for those that wait
// behind it. One transfer at a time.
class Pace
{
  public:
    // A new transfer, which is given its own time to pass. The rate goes on from the last: many
    // small ones in a row would not be held otherwise.
    void begin() { counting_ = false; }

    // Counts what passed at `now`. False once under 10 KB pass in 10 s: one transfer is served at a
    // time, and this one holds the turn of the others.
    bool keeps(core::Tick now, size_t bytes)
    {
        constexpr uint64_t WINDOW = 20'000'000; // 10 s of 0.5 us ticks
        constexpr size_t LEAST = 10240;
        if (!counting_) {
            counting_ = true;
            window_ = now;
            passed_ = 0;
        }
        passed_ += bytes;
        if (now.count() - window_.count() < WINDOW) {
            return true;
        }
        const bool kept = passed_ >= LEAST;
        window_ = now;
        passed_ = 0;
        return kept;
    }

    // How long to wait after `bytes` to stay under RATE.
    core::Ticks holdFor(core::Tick now, size_t bytes)
    {
        constexpr uint64_t SECOND = 2'000'000; // 0.5 us ticks
        const uint64_t cost = static_cast<uint64_t>(bytes) * SECOND / RATE;
        // The time spent on a piece is part of its cost. After a stall one piece is owed nothing,
        // no more: no burst to catch up.
        const core::Tick floor(now.count() > cost ? now.count() - cost : 0U);
        const core::Tick from = due_ < floor ? floor : due_;
        due_ = core::Tick(from.count() + cost);
        return now < due_ ? due_ - now : core::Ticks{};
    }

  private:
    // Bytes a second. With a page loading, core 0 is 40% idle in an upload at this rate and at the
    // 30% of its budget at 200 KB/s (#315); unheld, the watchdog resets the board (#312).
    static constexpr uint64_t RATE = 153600;

    core::Tick window_{}; // when the count started
    size_t passed_ = 0;   // since then
    core::Tick due_{};    // when what passed is paid at RATE
    bool counting_ = false;
};

} // namespace vertex::web
