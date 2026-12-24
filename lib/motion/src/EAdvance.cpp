#include "vertex/motion/EAdvance.hpp"

#include <cmath>

namespace vertex::motion
{

void EAdvance::reset()
{
    head_ = 0;
    count_ = 0;
    base_ = 0;
    frac_ = 0.0F;
}

void EAdvance::add(const PlannedBlock& planned, uint64_t start)
{
    const Block& b = planned.block;
    const float rate = static_cast<float>(b.steps[E_LANE]) / b.length_mm; // steps of E a mm
    const float f = static_cast<float>(TICK_HZ);
    Phase phases[PHASES];
    partPhases(planned, phases);
    float elapsed = 0.0F;
    uint64_t t0 = start;
    for (const Phase& p : phases) {
        elapsed += p.seconds * f;
        const uint64_t t1 = start + static_cast<uint64_t>(elapsed);
        if (t1 <= t0) {
            continue;
        }
        if (count_ == SPANS) {
            head_ = (head_ + 1U) % SPANS;
            --count_;
        }
        span(count_) = {t0,
                        t1,
                        base_,
                        frac_ + rate * p.s_mm,
                        rate * p.v / f,
                        rate * p.a / (f * f),
                        b.advance_s * f};
        ++count_;
        t0 = t1;
    }
    frac_ += rate * b.partLength();
    const int32_t whole = static_cast<int32_t>(std::lround(frac_));
    base_ += whole;
    // A block ends on a whole step: what the floats left over goes.
    frac_ = b.u_end >= 1.0F ? 0.0F : frac_ - static_cast<float>(whole);
}

void EAdvance::cut(uint64_t at)
{
    while (count_ > 0 && span(count_ - 1U).t0 >= at) {
        --count_;
        base_ = span(count_).base;
        frac_ = span(count_).e0;
    }
    if (count_ > 0 && span(count_ - 1U).t1 > at) {
        Span& s = span(count_ - 1U);
        s.t1 = at;
        const float dt = static_cast<float>(at - s.t0);
        base_ = s.base;
        frac_ = s.e0 + (s.v + 0.5F * s.a * dt) * dt;
    }
}

void EAdvance::forget(uint64_t before)
{
    while (count_ > 0 && span(0).t1 < before) {
        head_ = (head_ + 1U) % SPANS;
        --count_;
    }
}

uint64_t EAdvance::end() const
{
    return count_ > 0 ? span(count_ - 1U).t1 : 0;
}

float EAdvance::value(uint64_t t, int32_t from) const
{
    const int64_t centre = static_cast<int64_t>(t);
    const int64_t last = centre + HALF;
    const float half = static_cast<float>(HALF);
    float sum = 0.0F;
    int64_t at = centre - HALF;
    // Simpson's rule, exact here: on each piece the weight is linear and x a quadratic.
    const auto integrate = [&](int64_t until, const auto& x) {
        const int64_t stop = until < last ? until : last;
        while (at < stop) {
            const int64_t hi = at < centre && centre < stop ? centre : stop;
            const auto term = [&](int64_t u) {
                const float tau = static_cast<float>(u - centre);
                return (half - std::fabs(tau)) * x(u);
            };
            sum += static_cast<float>(hi - at) *
                   (term(at) + 4.0F * term(at + (hi - at) / 2) + term(hi));
            at = hi;
        }
    };
    float rest = static_cast<float>(base_ - from) + frac_;
    for (uint32_t i = 0; i < count_ && at < last; ++i) {
        const Span& s = span(i);
        const int64_t t0 = static_cast<int64_t>(s.t0);
        const int64_t t1 = static_cast<int64_t>(s.t1);
        if (t1 <= at) {
            continue;
        }
        const float origin = static_cast<float>(s.base - from) + s.e0;
        integrate(t0, [origin](int64_t) { return origin; });
        integrate(t1, [&s, origin, t0](int64_t u) {
            const float dt = static_cast<float>(u - t0);
            return origin + (s.v + 0.5F * s.a * dt) * dt + s.k * (s.v + s.a * dt);
        });
    }
    integrate(last, [rest](int64_t) { return rest; });
    return sum / (6.0F * half * half);
}

} // namespace vertex::motion
