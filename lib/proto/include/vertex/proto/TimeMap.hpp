#pragma once

#include <cstdint>

#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"

namespace vertex::proto
{

// The map from the toolhead's time to the main board's (time §3):
// main = main_ref + dt + dt * skew, dt = toolhead - toolhead_ref, skew in parts per billion.
// It is anchored at a pair of timestamps and computed from it each time, so the truncation of a
// tick never accumulates. The skew term is kept apart so that dt * skew fits in 64 bits for dt up
// to about 53 days at the limit (1,000 ppm), where (1 + skew) * dt would overflow after 5 hours.
class TimeMap
{
  public:
    static constexpr int32_t MAX_SKEW_PPB = 1'000'000; // 1,000 ppm: far beyond a crystal's error

    // The toolhead time passed to toMain is at or after toolhead_ref.
    [[nodiscard]] constexpr core::Status init(core::Tick toolhead_ref, core::Tick main_ref,
                                              int32_t skew_ppb)
    {
        if (skew_ppb < -MAX_SKEW_PPB || skew_ppb > MAX_SKEW_PPB) {
            return core::Status::SkewRange;
        }
        toolhead_ref_ = toolhead_ref;
        main_ref_ = main_ref;
        skew_ppb_ = skew_ppb;
        return core::Status::Ok;
    }

    constexpr core::Tick toMain(core::Tick toolhead) const
    {
        const uint64_t dt = toolhead.count() - toolhead_ref_.count();
        const int64_t correction = static_cast<int64_t>(dt) * skew_ppb_ / 1'000'000'000;
        return core::Tick(main_ref_.count() + dt + static_cast<uint64_t>(correction));
    }

    // The inverse, to within a tick. A main time before main_ref is allowed, as long as the result
    // is not before toolhead time zero.
    constexpr core::Tick toToolhead(core::Tick main) const
    {
        const int64_t dm = static_cast<int64_t>(main.count() - main_ref_.count());
        const int64_t dt = dm - dm * skew_ppb_ / (1'000'000'000 + skew_ppb_);
        return core::Tick(toolhead_ref_.count() + static_cast<uint64_t>(dt));
    }

  private:
    core::Tick toolhead_ref_;
    core::Tick main_ref_;
    int32_t skew_ppb_ = 0;
};

} // namespace vertex::proto
