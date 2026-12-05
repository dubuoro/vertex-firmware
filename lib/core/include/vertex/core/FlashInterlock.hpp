#pragma once

#include <atomic>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::core
{

// The lock of rule 2 (ADR 0014): held by motion or by flash writes, never by both, and neither side
// waits for it. Flash claims count, so the wrapper of an ESP-IDF write nests inside the gate and
// two writers do not refuse one another. Main board only: it needs a compare-exchange, which the
// Cortex-M0+ of the toolhead lacks. Place the instance in DRAM, never in .rodata.
class FlashInterlock
{
  public:
    [[nodiscard]] Status claimMotion()
    {
        int32_t expected = 0;
        return state_.compare_exchange_strong(expected, MOTION) ? Status::Ok : Status::Rejected;
    }
    void releaseMotion() { state_.store(0, std::memory_order_release); }

    [[nodiscard]] Status claimFlash()
    {
        int32_t seen = state_.load(std::memory_order_acquire);
        while (seen != MOTION) {
            if (state_.compare_exchange_weak(seen, seen + 1)) {
                return Status::Ok;
            }
        }
        return Status::Rejected;
    }
    void releaseFlash() { state_.fetch_sub(1, std::memory_order_release); }

    bool motionHeld() const { return state_.load(std::memory_order_acquire) == MOTION; }

  private:
    static constexpr int32_t MOTION = -1; // 0 free, above 0 the count of flash claims
    std::atomic<int32_t> state_{0};
};

} // namespace vertex::core
