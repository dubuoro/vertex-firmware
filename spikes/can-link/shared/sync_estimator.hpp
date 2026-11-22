// CAN link spike (issue #19, L2): the toolhead's estimate of the main board's time. Throwaway.
//
// Integer arithmetic only (the Cortex-M0+ has no FPU and the repository allows no double).
//
// Model: main time T = local time t + O(t), with O(t) = off + skew * (t - t_ref). `off` is in
// ns, `skew` in parts per billion, t and T in whole microseconds (64 bits, extended from the
// 32-bit counters by the caller). One pair (t, T) arrives per SYNC / FOLLOW_UP exchange.
//
// Filter: an alpha-beta (g-h) filter on (off, skew). With prediction p = off + skew * dt and
// residual r = measured - p:
//     off  <- p + r / a
//     skew <- skew + (r / dt) / b
// where a = min(n, ALPHA_DIV) and b = min(n, BETA_DIV) for the n-th pair, so the first pairs
// are weighted as a running average and the filter then settles to gains 1/ALPHA_DIV and
// 1/BETA_DIV. Gains are not tuned; they are the divisors in can_link_config.hpp.
#pragma once

#include <cstdint>

namespace can_link {

// The 64-bit value congruent to `raw` modulo 2^32 that is nearest to `ref`.
inline int64_t extend32(uint32_t raw, int64_t ref)
{
    const int32_t d = static_cast<int32_t>(raw - static_cast<uint32_t>(ref));
    return ref + d;
}

inline int64_t divRound(int64_t num, int64_t den)
{
    return (num >= 0) ? (num + den / 2) / den : -((-num + den / 2) / den);
}

inline int64_t absI64(int64_t v) { return v < 0 ? -v : v; }

class SyncEstimator {
public:
    struct Params {
        int32_t alpha_div;
        int32_t beta_div;
        uint32_t lock_pairs;
        int32_t lock_residual_ns;
        int32_t outlier_ns;
        int32_t bias_ns;
        uint32_t relock_outliers;  // consecutive outliers after which the baseline is taken as moved
    };

    explicit SyncEstimator(const Params& params) : p_(params) {}

    // t_us: local time at the SYNC reception. shared_us: main time at the SYNC transmit-done.
    // Returns false if the pair was dropped.
    bool update(int64_t t_us, int64_t shared_us)
    {
        const int64_t meas_ns = (shared_us - t_us) * 1000 + p_.bias_ns;
        if (n_ == 0) {
            restart(t_us, meas_ns);
            return true;
        }
        const int64_t dt_us = t_us - t_ref_us_;
        if (dt_us <= 0) {
            ++dropped_;
            return false;
        }
        const int64_t pred_ns = off_ns_ + (skew_ppb_ * dt_us) / 1'000'000;
        const int64_t r = meas_ns - pred_ns;
        if (locked() && absI64(r) > p_.outlier_ns) {
            // A pair this far off is a missed or misordered frame, not the clock. Dropping it
            // and counting it keeps one bad exchange from steering the rate.
            ++dropped_;
            if (++outlier_run_ < p_.relock_outliers) {
                return false;
            }
            // Every pair for this long is off by about the same: the main board restarted its
            // counter or a stamp shifted the baseline, not a frame lost or misordered (#50).
            // Starting over loses the rate estimate, which the filter learns again.
            ++relocks_;
            restart(t_us, meas_ns);
            return true;
        }
        outlier_run_ = 0;
        ++n_;
        const int64_t a = (n_ < static_cast<uint32_t>(p_.alpha_div)) ? n_ : p_.alpha_div;
        const int64_t b = (n_ < static_cast<uint32_t>(p_.beta_div)) ? n_ : p_.beta_div;
        off_ns_ = pred_ns + r / a;
        skew_ppb_ += (r * 1'000'000 / dt_us) / b;
        t_ref_us_ = t_us;
        resid_ns_ = r;
        const int64_t ar = absI64(r);
        mean_abs_ns_ = (n_ == 2) ? ar : mean_abs_ns_ + (ar - mean_abs_ns_) / 16;
        return true;
    }

    bool valid() const { return n_ >= 2; }
    bool locked() const { return n_ >= p_.lock_pairs && mean_abs_ns_ < p_.lock_residual_ns; }

    // Local time (us) at which the main clock reads shared_us. Two fixed-point passes: the
    // offset itself depends on the local time asked for, by at most skew * (error) ~ 1e-4 * us.
    int64_t sharedToLocalUs(int64_t shared_us) const
    {
        int64_t t = shared_us - divRound(off_ns_, 1000);
        for (int i = 0; i < 2; ++i) {
            const int64_t off = off_ns_ + (skew_ppb_ * (t - t_ref_us_)) / 1'000'000;
            t = divRound(shared_us * 1000 - off, 1000);
        }
        return t;
    }

    // Main time (us) at a local time.
    int64_t localToSharedUs(int64_t t_us) const
    {
        const int64_t off = off_ns_ + (skew_ppb_ * (t_us - t_ref_us_)) / 1'000'000;
        return divRound(t_us * 1000 + off, 1000);
    }

    uint32_t pairsUsed() const { return n_; }
    uint32_t pairsDropped() const { return dropped_; }
    uint32_t relocks() const { return relocks_; }
    int64_t offsetNs() const { return off_ns_; }
    int64_t skewPpb() const { return skew_ppb_; }
    int64_t lastResidualNs() const { return resid_ns_; }
    int64_t meanAbsResidualNs() const { return mean_abs_ns_; }

private:
    void restart(int64_t t_us, int64_t meas_ns)
    {
        off_ns_ = meas_ns;
        t_ref_us_ = t_us;
        skew_ppb_ = 0;
        resid_ns_ = 0;
        mean_abs_ns_ = 0;
        outlier_run_ = 0;
        n_ = 1;
    }

    Params p_;
    uint32_t n_ = 0;
    uint32_t dropped_ = 0;
    uint32_t outlier_run_ = 0;
    uint32_t relocks_ = 0;
    int64_t off_ns_ = 0;
    int64_t t_ref_us_ = 0;
    int64_t skew_ppb_ = 0;
    int64_t resid_ns_ = 0;
    int64_t mean_abs_ns_ = 0;
};

}  // namespace can_link
