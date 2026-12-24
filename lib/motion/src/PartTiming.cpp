#include "vertex/motion/PartTiming.hpp"

#include <cmath>

// The position of a part as a function of time, inverted per axis: the k-th step happens when the
// axis has covered k steps. With lam = 2 v0 / (v0 + v1), c = 4 (1 - lam) / (steps in the phase)
// and G = (v0 + v1) / (2 a) in ticks, t = (sqrt(lam^2 + c x) - lam) * G from the start of a ramp,
// mirrored from the end for the deceleration (ADR 0007).

namespace vertex::motion
{

namespace
{

constexpr float Q32 = 4294967296.0F;
constexpr float SCALE58 = 288230376151711744.0F; // 2^58
constexpr float SCALE29 = 536870912.0F;          // 2^29
constexpr float MAX_U62 = 4611686018427387904.0F;

struct Trapezoid
{
    float v_pk;
    float d_acc;
    float d_cru;
    float t_acc;
    float t_cru;
    float t_dec;
};

Trapezoid makeTrapezoid(float length, float v_in, float v_nom, float v_out, float a)
{
    Trapezoid p{};
    const float floor_v = v_in > v_out ? v_in : v_out;
    if (v_nom < floor_v) {
        v_nom = floor_v; // a square root can leave the entry speed one ulp above the limit
    }
    const float two_a = 2.0F * a;
    float d_acc = (v_nom * v_nom - v_in * v_in) / two_a;
    float d_dec = (v_nom * v_nom - v_out * v_out) / two_a;
    if (d_acc < 0.0F) {
        d_acc = 0.0F;
    }
    if (d_dec < 0.0F) {
        d_dec = 0.0F;
    }
    if (d_acc + d_dec <= length) {
        p.v_pk = v_nom;
        p.d_acc = d_acc;
        p.d_cru = length - d_acc - d_dec;
    } else {
        float pk = std::sqrt((two_a * length + v_in * v_in + v_out * v_out) * 0.5F);
        if (pk < floor_v) {
            pk = floor_v;
        }
        p.v_pk = pk;
        float da = (pk * pk - v_in * v_in) / two_a;
        if (da < 0.0F) {
            da = 0.0F;
        }
        p.d_acc = da > length ? length : da;
        p.d_cru = 0.0F;
    }
    p.t_acc = (p.v_pk - v_in) / a;
    p.t_dec = (p.v_pk - v_out) / a;
    p.t_cru = p.d_cru > 0.0F ? p.d_cru / p.v_pk : 0.0F;
    return p;
}

uint64_t toQ32(float x)
{
    return x <= 0.0F ? 0 : static_cast<uint64_t>(x * Q32);
}

uint64_t toU62(float x)
{
    if (x <= 0.0F) {
        return 0;
    }
    return static_cast<uint64_t>(x > MAX_U62 ? MAX_U62 : x);
}

int32_t clampStep(float v, int32_t lo, int32_t hi)
{
    const int32_t k = static_cast<int32_t>(std::floor(v));
    return k < lo ? lo : (k > hi ? hi : k);
}

// G in fixed point with as many fractional bits as fit, so that (r - lam) * G < 2^62.
void scaleG(float g, uint64_t& g_i, uint8_t& sh)
{
    const float v = g * 8.0F; // r carries 29 fractional bits, the result 32
    g_i = 0;
    sh = 0;
    if (v <= 0.0F) {
        return;
    }
    int e = 0;
    const float m = std::frexp(v, &e); // v = m * 2^e, m in [0.5, 1)
    int q = 32 - e;
    q = q < 0 ? 0 : (q > 62 ? 62 : q);
    g_i = static_cast<uint64_t>(std::ldexp(m, e + q));
    sh = static_cast<uint8_t>(q);
}

// The floor of the square root of m, for m >= 2^30: a chord as the seed, two Newton steps, which
// end at most one above.
// ISR-SAFE
VERTEX_RAM_CODE uint32_t isqrt32(uint32_t m)
{
    uint32_t s = 21845U + m / 98304U;
    s = (s + m / s) >> 1U;
    s = (s + m / s) >> 1U;
    if (s > 0xFFFFU) {
        s = 0xFFFFU;
    }
    return s * s > m ? s - 1U : s;
}

} // namespace

// Karatsuba square root (Zimmermann, "Karatsuba Square Root", INRIA RR-3805): the root of the high
// word gives the high half, one 32-bit division the low half, and the result is at most one above.
// Three hardware divisions in all, against 32 rounds of 64-bit compares digit by digit, which did
// not fit the fill budget (#20).
// ISR-SAFE
VERTEX_RAM_CODE uint32_t isqrt64(uint64_t x)
{
    if (x == 0) {
        return 0;
    }
    const uint32_t top = static_cast<uint32_t>(x >> 32U);
    const int zeros = top != 0 ? __builtin_clz(top) : 32 + __builtin_clz(static_cast<uint32_t>(x));
    const uint32_t shift = static_cast<uint32_t>(zeros) & ~1U; // even, so the root shifts by half
    const uint64_t n = x << shift;
    const uint32_t hi = static_cast<uint32_t>(n >> 32U);
    const uint32_t lo = static_cast<uint32_t>(n);

    const uint32_t s1 = isqrt32(hi);
    // (r1 2^16 + lo[31:16]) / (2 s1), halved so that the numerator fits 32 bits
    const uint32_t half = ((hi - s1 * s1) << 15U) | (lo >> 17U);
    const uint32_t q = half / s1;
    const uint32_t u = 2U * (half - q * s1) + ((lo >> 16U) & 1U);

    uint64_t s = (static_cast<uint64_t>(s1) << 16U) + q;
    if (((static_cast<uint64_t>(u) << 16U) | (lo & 0xFFFFU)) < static_cast<uint64_t>(q) * q) {
        --s;
    }
    return static_cast<uint32_t>(s >> (shift / 2U));
}

namespace
{

// Ticks from rest on a ramp, in Q32: (sqrt(a + b i) - lam) * G.
// ISR-SAFE
VERTEX_RAM_CODE int64_t rampTicks(uint64_t a, uint64_t b, int32_t i, uint64_t lam, uint64_t g,
                                  uint8_t sh)
{
    int64_t xx = static_cast<int64_t>(a) + static_cast<int64_t>(b) * i;
    if (xx < 0) {
        xx = 0;
    }
    const int64_t d =
        static_cast<int64_t>(isqrt64(static_cast<uint64_t>(xx))) - static_cast<int64_t>(lam);
    return d <= 0 ? 0 : static_cast<int64_t>((static_cast<uint64_t>(d) * g) >> sh);
}

} // namespace

void partPhases(const PlannedBlock& planned, Phase (&out)[PHASES])
{
    const Block& b = planned.block;
    const Trapezoid pr =
        makeTrapezoid(b.partLength(), planned.v_in, b.nominal_v, planned.v_out, b.accel);
    out[0] = {pr.t_acc, 0.0F, planned.v_in, b.accel};
    out[1] = {pr.t_cru, pr.d_acc, pr.v_pk, 0.0F};
    out[2] = {pr.t_dec, pr.d_acc + pr.d_cru, pr.v_pk, -b.accel};
}

void setupPart(PartTiming& p, const PlannedBlock& planned, uint64_t start_tick, int64_t frac_q)
{
    const Block& b = planned.block;
    const float f = static_cast<float>(TICK_HZ);
    const float len = b.partLength();
    const Trapezoid pr = makeTrapezoid(len, planned.v_in, b.nominal_v, planned.v_out, b.accel);
    const float ta = pr.t_acc * f;
    const float tc = pr.t_cru * f;
    const float td = pr.t_dec * f;
    p.start_tick = start_tick;
    p.frac_q = frac_q;
    p.total_q = toQ32(ta + tc + td);
    p.ends_moving = planned.v_out > 0.0F;

    const float vs_a = pr.v_pk + planned.v_in;
    const float vs_d = pr.v_pk + planned.v_out;
    const float lam_a = vs_a > 0.0F ? 2.0F * planned.v_in / vs_a : 0.0F;
    const float lam_d = vs_d > 0.0F ? 2.0F * planned.v_out / vs_d : 0.0F;
    const float oml_a = vs_a > 0.0F ? (pr.v_pk - planned.v_in) / vs_a : 0.0F;
    const float oml_d = vs_d > 0.0F ? (pr.v_pk - planned.v_out) / vs_d : 0.0F;
    p.lam_a = toU62(lam_a * SCALE29);
    p.lam_d = toU62(lam_d * SCALE29);
    scaleG(vs_a / (2.0F * b.accel) * f, p.g_a, p.sh_a);
    scaleG(vs_d / (2.0F * b.accel) * f, p.g_d, p.sh_d);

    const float wa = len > 0.0F ? pr.d_acc / len : 0.0F;
    const float wc = len > 0.0F ? (pr.d_acc + pr.d_cru) / len : 0.0F;

    for (uint8_t a = 0; a < LANES; ++a) {
        const int32_t n = b.steps[a] < 0 ? -b.steps[a] : b.steps[a];
        p.dir[a] = static_cast<int8_t>(b.steps[a] > 0 ? 1 : (b.steps[a] < 0 ? -1 : 0));
        p.k_first[a] = b.k_first[a];
        p.k_last[a] = b.k_last[a] < n ? b.k_last[a] : n;
        const float kb = static_cast<float>(n) * b.u_begin;
        const float ke = static_cast<float>(n) * b.u_end;
        const float m = ke - kb;
        if (p.k_last[a] <= p.k_first[a] || m <= 0.0F) {
            p.k_last[a] = p.k_first[a];
            p.ka_last[a] = p.k_first[a];
            p.kc_last[a] = p.k_first[a];
            continue;
        }
        const float xa = wa * m;
        const float xc = wc * m;
        const float xd = m - xc;
        p.ka_last[a] = clampStep(kb + xa, p.k_first[a], p.k_last[a]);
        p.kc_last[a] = clampStep(kb + xc, p.ka_last[a], p.k_last[a]);

        const float ca = xa > 0.0F ? 4.0F * oml_a / xa : 0.0F;
        p.kca[a] = static_cast<int32_t>(std::ceil(kb));
        const float fa = static_cast<float>(p.kca[a]) - kb;
        p.a_a[a] = toU62((lam_a * lam_a + ca * fa) * SCALE58);
        p.b_a[a] = toU62(ca * SCALE58);

        const float cd = xd > 0.0F ? 4.0F * oml_d / xd : 0.0F;
        p.kef[a] = static_cast<int32_t>(std::floor(ke));
        const float fe = ke - static_cast<float>(p.kef[a]);
        p.a_d[a] = toU62((lam_d * lam_d + cd * fe) * SCALE58);
        p.b_d[a] = toU62(cd * SCALE58);

        const float pc = (xc > xa && tc > 0.0F) ? tc / (xc - xa) : 0.0F;
        p.pc_q[a] = toQ32(pc);
        float fc = static_cast<float>(p.ka_last[a] + 1) - (kb + xa);
        if (fc < 0.0F) {
            fc = 0.0F;
        }
        p.cru_q[a] = toQ32(ta) + toQ32(fc * pc);
    }
}

uint64_t stepTick(const PartTiming& p, uint8_t a, int32_t k)
{
    int64_t tq;
    if (k <= p.ka_last[a]) {
        tq = rampTicks(p.a_a[a], p.b_a[a], k - p.kca[a], p.lam_a, p.g_a, p.sh_a);
    } else if (k <= p.kc_last[a]) {
        const int64_t i = k - (p.ka_last[a] + 1);
        tq = static_cast<int64_t>(p.cru_q[a] + static_cast<uint64_t>(i) * p.pc_q[a]);
    } else {
        tq = static_cast<int64_t>(p.total_q) -
             rampTicks(p.a_d[a], p.b_d[a], p.kef[a] - k, p.lam_d, p.g_d, p.sh_d);
    }
    int64_t v = tq + p.frac_q + (1LL << 31U);
    if (v < 0) {
        v = 0;
    }
    return p.start_tick + static_cast<uint64_t>(v >> 32U);
}

CutPoint cutPart(const PartTiming& p, const PlannedBlock& planned, uint64_t cut_tick)
{
    const Block& b = planned.block;
    CutPoint out{};
    // The steps counted by the times the interrupt uses, so that both agree on every one.
    for (uint8_t a = 0; a < LANES; ++a) {
        int32_t lo = p.k_first[a];
        int32_t hi = p.k_last[a];
        while (lo < hi) {
            const int32_t mid = lo + (hi - lo + 1) / 2;
            if (stepTick(p, a, mid) < cut_tick) {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        out.k[a] = lo;
    }
    const float f = static_cast<float>(TICK_HZ);
    const float len = b.partLength();
    const Trapezoid pr = makeTrapezoid(len, planned.v_in, b.nominal_v, planned.v_out, b.accel);
    float t = cut_tick > p.start_tick ? static_cast<float>(cut_tick - p.start_tick) / f : 0.0F;
    float s;
    if (t < pr.t_acc) {
        s = (planned.v_in + 0.5F * b.accel * t) * t;
        out.v = planned.v_in + b.accel * t;
    } else if (t < pr.t_acc + pr.t_cru) {
        s = pr.d_acc + pr.v_pk * (t - pr.t_acc);
        out.v = pr.v_pk;
    } else if (t < pr.t_acc + pr.t_cru + pr.t_dec) {
        t -= pr.t_acc + pr.t_cru;
        s = pr.d_acc + pr.d_cru + (pr.v_pk - 0.5F * b.accel * t) * t;
        out.v = pr.v_pk - b.accel * t;
    } else {
        s = len;
        out.v = planned.v_out;
    }
    s = s > len ? len : s;
    out.u = s >= len ? b.u_end : b.u_begin + s / b.length_mm;
    return out;
}

void advanceCursor(uint64_t& tick, int64_t& frac_q, uint64_t total_q)
{
    const int64_t sum = frac_q + static_cast<int64_t>(total_q);
    const int64_t whole = (sum + (1LL << 31U)) >> 32U;
    tick += static_cast<uint64_t>(whole);
    frac_q = sum - (whole << 32U);
}

} // namespace vertex::motion
