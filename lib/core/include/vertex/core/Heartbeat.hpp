#pragma once

#include <cstdint>

#include "vertex/core/Tick.hpp"

namespace vertex::core
{

// One context counts its passes, another watches the count (#26): when it has not moved for the
// limit, the watched context is taken as hung. The count is read by the caller, so the watch
// holds no atomic and belongs to the watching context alone. A wrap of the count is a move.
class HeartbeatWatch
{
  public:
    explicit constexpr HeartbeatWatch(Ticks limit) : limit_(limit) {}

    // Forgets the wait: the count and the time it is taken from now. For the times the watched
    // context is not expected to run, and at the start.
    void rearm(Tick now, uint32_t count)
    {
        last_count_ = count;
        moved_at_ = now;
    }

    // True when `count` has not moved for the limit. Keeps the longest time between two moves.
    bool stale(Tick now, uint32_t count)
    {
        if (count != last_count_) {
            const Ticks gap = now - moved_at_;
            if (longest_ < gap) {
                longest_ = gap;
            }
            last_count_ = count;
            moved_at_ = now;
            return false;
        }
        return !((now - moved_at_) < limit_);
    }

    // The longest time seen between two moves of the count since the last clear.
    Ticks longest() const { return longest_; }
    void clearLongest() { longest_ = Ticks(); }

  private:
    Ticks limit_;
    uint32_t last_count_ = 0;
    Tick moved_at_{};
    Ticks longest_{};
};

} // namespace vertex::core
