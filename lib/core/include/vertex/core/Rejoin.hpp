#pragma once

// When the network is asked for again after a failure, and what is worth saying of it (#190).
#include <cstdint>

#include "vertex/core/Tick.hpp"

namespace vertex::core
{

enum class LinkNotice : uint8_t { None, Lost, JoinFailed };

class Rejoin
{
  public:
    static constexpr Ticks PERIOD{10'000'000}; // 5 s

    void joined()
    {
        down_ = false;
        was_joined_ = true;
    }

    // A join that failed or a network that went away: said at the first of a run of them.
    LinkNotice failed(Tick now)
    {
        const bool first = !down_;
        down_ = true;
        since_ = now;
        if (!first) {
            return LinkNotice::None;
        }
        return was_joined_ ? LinkNotice::Lost : LinkNotice::JoinFailed;
    }

    // True when an attempt is to be made, and then not again for a period: one that brings no
    // answer is repeated.
    bool due(Tick now)
    {
        if (!down_ || now - since_ < PERIOD) {
            return false;
        }
        since_ = now;
        return true;
    }

  private:
    Tick since_;
    bool down_ = false;
    bool was_joined_ = false;
};

} // namespace vertex::core
