#include "shaper.h"

namespace vertex::spike
{

namespace
{

constexpr size_t MAX_PARTS = 8192;
int32_t g_cum[MAX_PARTS + 1];

/// p(t) - K in steps, where K is a whole step count. The integer part (steps of the parts
/// before) is subtracted from K exactly before the float part is added, so the result keeps
/// float precision near the crossing instead of near the total.
float positionMinusK(const PartTiming* parts, size_t n, int axis, int64_t t, int32_t k,
                     ShaperStats& stats)
{
    ++stats.position_evals;
    if (t < static_cast<int64_t>(parts[0].start_tick)) {
        return static_cast<float>(0 - k);
    }
    // Binary search: last part with start_tick <= t.
    size_t lo = 0;
    size_t hi = n;
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
        if (static_cast<int64_t>(parts[mid].start_tick) <= t) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    const PartTiming& p = parts[lo];
    if (t >= static_cast<int64_t>(p.end_tick)) {
        return static_cast<float>(g_cum[lo + 1] - k);
    }
    const float f = static_cast<float>(TICK_HZ);
    const float off = static_cast<float>(t - static_cast<int64_t>(p.start_tick)) -
                      static_cast<float>(p.frac_q) / 4294967296.0F;
    const ProfileState st = profileAt(p.prof, off / f);
    const float len = p.prof.d_acc + p.prof.d_cru + p.prof.d_dec;
    float u = len > 0.0F ? st.s / len : 1.0F;
    u = u > 1.0F ? 1.0F : (u < 0.0F ? 0.0F : u);
    const float local = p.kb[axis] + u * p.m[axis] - static_cast<float>(p.k_first[axis]);
    return static_cast<float>(g_cum[lo] - k) + static_cast<float>(p.dir[axis]) * local;
}

}  // namespace

size_t shapedStepTicks(const PartTiming* parts, size_t n, int axis, const TwoImpulseShaper& sh,
                       Tick* out, size_t capacity, ShaperStats& stats)
{
    if (n == 0 || n > MAX_PARTS) {
        return 0;
    }
    g_cum[0] = 0;
    for (size_t i = 0; i < n; ++i) {
        g_cum[i + 1] = g_cum[i] + parts[i].dir[axis] * (parts[i].k_last[axis] - parts[i].k_first[axis]);
    }
    const int64_t t_end = static_cast<int64_t>(parts[n - 1].end_tick) + sh.delay_ticks;
    const float w1 = sh.w1;
    const float w2 = 1.0F - sh.w1;
    int64_t t_prev = static_cast<int64_t>(parts[0].start_tick);
    size_t written = 0;
    int32_t cur = 0;  // signed position after the steps written
    stats.truncated = false;
    for (;;) {
        // +1 when the shaped position is a whole step above `cur`, -1 a whole step below.
        auto crossed = [&](int64_t t) {
            const float a = positionMinusK(parts, n, axis, t, cur, stats);
            const float b = positionMinusK(parts, n, axis, t - static_cast<int64_t>(sh.delay_ticks),
                                           cur, stats);
            const float d = w1 * a + w2 * b;
            return d >= 1.0F ? 1 : (d <= -1.0F ? -1 : 0);
        };
        // Exponential search upwards from the previous step, then bisection.
        int64_t lo = t_prev;
        int64_t step = 64;
        int64_t hi = lo + step;
        int dir_hi = 0;
        while (hi < t_end && (dir_hi = crossed(hi)) == 0) {
            lo = hi;
            step *= 2;
            hi = lo + step;
            ++stats.search_iterations;
        }
        if (hi >= t_end) {
            hi = t_end;
            dir_hi = crossed(hi);
            if (dir_hi == 0) {
                break;  // the position has arrived: no step left to place
            }
        }
        while (hi - lo > 1) {
            const int64_t mid = lo + (hi - lo) / 2;
            const int r = crossed(mid);
            if (r != 0) {
                hi = mid;
                dir_hi = r;
            } else {
                lo = mid;
            }
            ++stats.search_iterations;
        }
        if (written >= capacity) {
            stats.truncated = true;  // a step is left and there is no room for it
            break;
        }
        out[written++] = static_cast<Tick>(hi);
        cur += dir_hi;
        t_prev = hi;
        ++stats.steps;
    }
    stats.end_pos = cur;
    return written;
}

}  // namespace vertex::spike
