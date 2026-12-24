#pragma once

#include <cstdint>

#include "vertex/core/Tick.hpp"
#include "vertex/proto/TimeMap.hpp"

namespace vertex::proto
{

// The toolhead's estimate of the main board clock (time §3), from one pair for each SYNC and
// FOLLOW_UP: the local tick at the reception of the SYNC and the main tick at its transmit-done.
// An alpha-beta filter on the offset (main minus local, in 1/1000 tick) and the skew (parts per
// billion), in integers: the first pairs weigh as a running average, then the gains settle. The
// gains and the thresholds are those of the link spike (#19); none has been tuned.
class ClockEstimator
{
  public:
    static constexpr uint32_t LOCK_PAIRS = 16;

    void add(core::Tick local, uint32_t main_low)
    {
        if (pairs_ == 0) {
            restart(local, main_low);
            return;
        }
        const int64_t dt = static_cast<int64_t>(local.count() - ref_.count());
        if (dt <= 0) {
            return;
        }
        const int64_t predicted = offset_ + skew_ * dt / 1'000'000;
        const int64_t main = static_cast<int64_t>(extend(main_low, local).count());
        const int64_t residual = (main - static_cast<int64_t>(local.count())) * MILLI - predicted;
        const int64_t magnitude = residual < 0 ? -residual : residual;
        if (locked() && magnitude > OUTLIER) {
            // A missed or misordered frame, not the clock. A run of them is a clock that moved:
            // the main board restarted (#50).
            if (++outliers_ >= RELOCK_OUTLIERS) {
                restart(local, main_low);
            }
            return;
        }
        outliers_ = 0;
        ++pairs_;
        offset_ = predicted + residual / gain(ALPHA_DIV);
        skew_ += residual * 1'000'000 / dt / gain(BETA_DIV);
        ref_ = local;
        mean_residual_ =
            pairs_ == 2 ? magnitude : mean_residual_ + (magnitude - mean_residual_) / 16;
        if (pairs_ >= LOCK_PAIRS && mean_residual_ < LOCK_RESIDUAL) {
            locked_ = true;
        } else if (mean_residual_ >= UNLOCK_RESIDUAL) {
            locked_ = false;
        }
    }

    // Taken at LOCK_RESIDUAL and dropped at UNLOCK_RESIDUAL, so that a residual near one value
    // does not turn it on and off (#237).
    bool locked() const { return locked_; }

    // The whole main time of its low 32 bits, next to what the estimate gives for `near`.
    core::Tick extend(uint32_t main_low, core::Tick near) const
    {
        const int64_t dt = static_cast<int64_t>(near.count() - ref_.count());
        const uint64_t main =
            near.count() + static_cast<uint64_t>((offset_ + skew_ * dt / 1'000'000) / MILLI);
        return core::Tick(nearest(main_low, main));
    }

    // Meaningful once there is a pair.
    TimeMap map() const
    {
        int64_t skew = skew_;
        skew = skew > TimeMap::MAX_SKEW_PPB ? TimeMap::MAX_SKEW_PPB : skew;
        skew = skew < -TimeMap::MAX_SKEW_PPB ? -TimeMap::MAX_SKEW_PPB : skew;
        TimeMap out;
        (void)out.init(ref_, core::Tick(ref_.count() + static_cast<uint64_t>(offset_ / MILLI)),
                       static_cast<int32_t>(skew)); // held in range above
        return out;
    }

  private:
    static constexpr int64_t MILLI = 1000;
    static constexpr int64_t ALPHA_DIV = 8;
    static constexpr int64_t BETA_DIV = 128;
    static constexpr int64_t LOCK_RESIDUAL = 10 * MILLI;   // 5 us
    static constexpr int64_t UNLOCK_RESIDUAL = 40 * MILLI; // 20 us
    static constexpr int64_t OUTLIER = 400 * MILLI;        // 200 us
    static constexpr uint32_t RELOCK_OUTLIERS = 8;
    // The estimate counts main time from here, so that a main board behind the toolhead does not
    // go below zero. Whoever extends a main time does it through extend(), in the same frame.
    static constexpr uint64_t BASE = 1ULL << 32U;

    static uint64_t nearest(uint32_t low, uint64_t ref)
    {
        const int32_t d = static_cast<int32_t>(low - static_cast<uint32_t>(ref));
        return ref + static_cast<uint64_t>(static_cast<int64_t>(d));
    }
    int64_t gain(int64_t settled) const
    {
        return static_cast<int64_t>(pairs_) < settled ? static_cast<int64_t>(pairs_) : settled;
    }
    void restart(core::Tick local, uint32_t main_low)
    {
        const uint64_t main = nearest(main_low, local.count() + BASE);
        offset_ = static_cast<int64_t>(main - local.count()) * MILLI;
        ref_ = local;
        skew_ = 0;
        mean_residual_ = 0;
        outliers_ = 0;
        pairs_ = 1;
        locked_ = false;
    }

    core::Tick ref_{};
    int64_t offset_ = 0;
    int64_t skew_ = 0;
    int64_t mean_residual_ = 0;
    uint32_t pairs_ = 0;
    uint32_t outliers_ = 0;
    bool locked_ = false;
};

} // namespace vertex::proto
