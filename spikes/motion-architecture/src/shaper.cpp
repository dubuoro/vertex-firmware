#include "shaper.h"

#include <cmath>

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

namespace
{
ImpulseShaper normalised(size_t n, const float amp[3], const float time_s[3])
{
    ImpulseShaper s;
    s.n = n;
    float sum = 0.0F;
    for (size_t i = 0; i < n; ++i) {
        sum += amp[i];
    }
    for (size_t i = 0; i < n; ++i) {
        s.a[i] = amp[i] / sum;
        s.t[i] = static_cast<uint32_t>(std::lround(time_s[i] * static_cast<float>(TICK_HZ)));
    }
    return s;
}
float dampingK(float zeta)
{
    return std::exp(-zeta * 3.14159265F / std::sqrt(1.0F - zeta * zeta));
}
float dampedPeriod(float f_hz, float zeta)
{
    return 1.0F / (f_hz * std::sqrt(1.0F - zeta * zeta));
}
}  // namespace

ImpulseShaper makeShaperZv(float f_hz, float zeta)
{
    const float k = dampingK(zeta);
    const float td = dampedPeriod(f_hz, zeta);
    const float a[3] = {1.0F, k, 0.0F};
    const float t[3] = {0.0F, 0.5F * td, 0.0F};
    return normalised(2, a, t);
}

ImpulseShaper makeShaperMzv(float f_hz, float zeta)
{
    const float k = dampingK(zeta);
    const float td = dampedPeriod(f_hz, zeta);
    const float a1 = 1.0F - 1.0F / std::sqrt(2.0F);
    const float a[3] = {a1, (std::sqrt(2.0F) - 1.0F) * k, a1 * k * k};
    const float t[3] = {0.0F, 0.375F * td, 0.75F * td};
    return normalised(3, a, t);
}

ImpulseShaper makeShaperEi(float f_hz, float zeta)
{
    const float k = dampingK(zeta);
    const float td = dampedPeriod(f_hz, zeta);
    const float v = 0.05F;
    const float a1 = 0.25F * (1.0F + v);
    const float a[3] = {a1, 0.5F * (1.0F - v) * k, a1 * k * k};
    const float t[3] = {0.0F, 0.5F * td, td};
    return normalised(3, a, t);
}

size_t shapedStepTicks(const PartTiming* parts, size_t n, int axis, const TwoImpulseShaper& sh,
                       Tick* out, size_t capacity, ShaperStats& stats)
{
    ImpulseShaper s;
    s.n = 2;
    s.a[0] = sh.w1;
    s.a[1] = 1.0F - sh.w1;
    s.t[1] = sh.delay_ticks;
    return shapedStepTicks(parts, n, axis, s, out, capacity, stats);
}

size_t shapedStepTicks(const PartTiming* parts, size_t n, int axis, const ImpulseShaper& sh,
                       Tick* out, size_t capacity, ShaperStats& stats)
{
    if (n == 0 || n > MAX_PARTS || sh.n == 0 || sh.n > 3) {
        return 0;
    }
    g_cum[0] = 0;
    for (size_t i = 0; i < n; ++i) {
        g_cum[i + 1] = g_cum[i] + parts[i].dir[axis] * (parts[i].k_last[axis] - parts[i].k_first[axis]);
    }
    const int64_t t_end = static_cast<int64_t>(parts[n - 1].end_tick) + sh.t[sh.n - 1];
    int64_t t_prev = static_cast<int64_t>(parts[0].start_tick);
    size_t written = 0;
    int32_t cur = 0;  // signed position after the steps written
    stats.truncated = false;
    for (;;) {
        // +1 when the shaped position is a whole step above `cur`, -1 a whole step below.
        auto crossed = [&](int64_t t) {
            float d = 0.0F;
            for (size_t i = 0; i < sh.n; ++i) {
                d += sh.a[i] * positionMinusK(parts, n, axis, t - static_cast<int64_t>(sh.t[i]), cur,
                                              stats);
            }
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
