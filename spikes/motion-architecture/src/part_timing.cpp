#include "part_timing.h"

#include <cmath>

namespace vertex::spike
{

namespace
{

constexpr float Q32 = 4294967296.0F;
constexpr float SCALE58 = 288230376151711744.0F;  // 2^58
constexpr float SCALE29 = 536870912.0F;           // 2^29
constexpr float MAX_B = 4611686018427387904.0F;   // 2^62

uint64_t toQ32(float x)
{
    return x <= 0.0F ? 0 : static_cast<uint64_t>(x * Q32);
}

uint64_t toU64Clamped(float x)
{
    if (x <= 0.0F) {
        return 0;
    }
    if (x > MAX_B) {
        x = MAX_B;
    }
    return static_cast<uint64_t>(x);
}

int32_t clampI(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/// Floor of the square root of a 64-bit value, digit by digit (about 32 iterations).
uint32_t isqrt64(uint64_t x)
{
    uint64_t res = 0;
    uint64_t bit = 1ULL << 62U;
    while (bit > x) {
        bit >>= 2U;
    }
    while (bit != 0) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1U) + bit;
        } else {
            res >>= 1U;
        }
        bit >>= 2U;
    }
    return static_cast<uint32_t>(res);
}

/// G in 32-bit fixed point with as many fractional bits as fit, so that (r - lam) * G < 2^62.
/// The exponent comes from frexp (a bit field read, not arithmetic).
void scaleG(float g, uint64_t& g_i, uint8_t& sh)
{
    const float v = g * 8.0F;  // r carries 29 fractional bits, the result 32
    if (v <= 0.0F) {
        g_i = 0;
        sh = 0;
        return;
    }
    int e = 0;
    const float m = std::frexp(v, &e);  // v = m * 2^e, m in [0.5, 1)
    int q = 32 - e;                     // so that v * 2^q is in [2^31, 2^32)
    if (q < 0) {
        q = 0;
    }
    if (q > 62) {
        q = 62;
    }
    g_i = static_cast<uint64_t>(std::ldexp(m, e + q));
    sh = static_cast<uint8_t>(q);
}

}  // namespace

void setupPart(PartTiming& p, const PlannedBlock& pb, Tick start, int64_t frac_q, OpCounts& ops)
{
    const Block& b = pb.block;
    const float f = static_cast<float>(TICK_HZ);
    const float len = b.partLength();
    p.prof = makeProfile(len, pb.v_in, b.nominal_v, pb.v_out, b.accel);
    const Profile& pr = p.prof;
    p.start_tick = start;
    p.frac_q = frac_q;
    p.ta = pr.t_acc * f;
    p.tc = pr.t_cru * f;
    p.td = pr.t_dec * f;
    p.total_q = toQ32(p.ta + p.tc + p.td);
    p.ta_q = toQ32(p.ta);
    p.frac_half = static_cast<float>(frac_q) / Q32 + 0.5F;

    const float vs_a = pr.v_pk + pr.v_in;
    const float vs_d = pr.v_pk + pr.v_out;
    p.lam_a = vs_a > 0.0F ? 2.0F * pr.v_in / vs_a : 0.0F;
    p.lam_d = vs_d > 0.0F ? 2.0F * pr.v_out / vs_d : 0.0F;
    const float oml_a = vs_a > 0.0F ? (pr.v_pk - pr.v_in) / vs_a : 0.0F;
    const float oml_d = vs_d > 0.0F ? (pr.v_pk - pr.v_out) / vs_d : 0.0F;
    p.lam_a2 = p.lam_a * p.lam_a;
    p.lam_d2 = p.lam_d * p.lam_d;
    p.ga = vs_a / (2.0F * pr.a) * f;
    p.gd = vs_d / (2.0F * pr.a) * f;
    p.lam_a_i = toU64Clamped(p.lam_a * SCALE29);
    p.lam_d_i = toU64Clamped(p.lam_d * SCALE29);
    scaleG(p.ga, p.g_a_i, p.sh_a);
    scaleG(p.gd, p.g_d_i, p.sh_d);

    const float wa = len > 0.0F ? pr.d_acc / len : 0.0F;
    const float wc = len > 0.0F ? (pr.d_acc + pr.d_cru) / len : 0.0F;
    // Hand count of the float work above (cruise case; a triangle adds one square root): the
    // header of the part is 39 multiplies or adds and 8 divides, makeProfile adds 12 and 5.
    ops.fmul += 39 + 12;
    ops.fdiv += 8 + 5;

    for (int a = 0; a < AXES; ++a) {
        p.n[a] = b.steps[a] < 0 ? -b.steps[a] : b.steps[a];
        p.dir[a] = static_cast<int8_t>(b.steps[a] > 0 ? 1 : (b.steps[a] < 0 ? -1 : 0));
        p.k_first[a] = b.k_first[a];
        p.k_last[a] = b.k_last[a] < p.n[a] ? b.k_last[a] : p.n[a];
        p.kb[a] = static_cast<float>(p.n[a]) * b.u_begin;
        p.ke[a] = static_cast<float>(p.n[a]) * b.u_end;
        p.m[a] = p.ke[a] - p.kb[a];
        p.ka_last[a] = p.k_first[a];
        p.kc_last[a] = p.k_first[a];
        if (p.k_last[a] <= p.k_first[a] || p.m[a] <= 0.0F) {
            p.k_last[a] = p.k_first[a];
            continue;
        }
        const float xa = wa * p.m[a];
        const float xc = wc * p.m[a];
        p.xa[a] = xa;
        p.ka_last[a] = clampI(static_cast<int32_t>(std::floor(p.kb[a] + xa)), p.k_first[a],
                              p.k_last[a]);
        p.kc_last[a] = clampI(static_cast<int32_t>(std::floor(p.kb[a] + xc)), p.ka_last[a],
                              p.k_last[a]);
        const float xd = p.m[a] - xc;

        // Accel constants.
        p.ca[a] = xa > 0.0F ? 4.0F * oml_a / xa : 0.0F;
        p.kca[a] = static_cast<int32_t>(std::ceil(p.kb[a]));
        const float fa = static_cast<float>(p.kca[a]) - p.kb[a];
        p.a_a[a] = toU64Clamped((p.lam_a2 + p.ca[a] * fa) * SCALE58);
        p.b_a[a] = toU64Clamped(p.ca[a] * SCALE58);
        // Decel constants.
        p.cd[a] = xd > 0.0F ? 4.0F * oml_d / xd : 0.0F;
        p.kef[a] = static_cast<int32_t>(std::floor(p.ke[a]));
        const float fe = p.ke[a] - static_cast<float>(p.kef[a]);
        p.a_d[a] = toU64Clamped((p.lam_d2 + p.cd[a] * fe) * SCALE58);
        p.b_d[a] = toU64Clamped(p.cd[a] * SCALE58);
        // Cruise constants.
        p.pc[a] = (xc > xa && p.tc > 0.0F) ? p.tc / (xc - xa) : 0.0F;
        p.pc_q[a] = toQ32(p.pc[a]);
        float fc = static_cast<float>(p.ka_last[a] + 1) - (p.kb[a] + xa);
        if (fc < 0.0F) {
            fc = 0.0F;
        }
        p.cru_q[a] = p.ta_q + toQ32(fc * p.pc[a]);
        // Hand count of this axis: 33 multiplies, adds or conversions and 3 divides.
        ops.fmul += 33;
        ops.fdiv += 3;
    }
    ++ops.parts;
}

Tick stepTick(const PartTiming& p, int a, int32_t k, FillMode mode, OpCounts& ops)
{
    ++ops.steps;
    if (mode == FillMode::Float) {
        float t;
        const float x = static_cast<float>(k) - p.kb[a];
        ops.fmul += 1;
        if (k <= p.ka_last[a]) {
            const float xx = x < 0.0F ? 0.0F : x;
            const float s = std::sqrt(p.lam_a2 + p.ca[a] * xx);
            t = (s - p.lam_a) * p.ga;
            ops.fmul += 4;
            ops.fsqrt += 1;
        } else if (k <= p.kc_last[a]) {
            t = p.ta + (x - p.xa[a]) * p.pc[a];
            ops.fmul += 3;
        } else {
            const float xe = p.ke[a] - static_cast<float>(k);
            const float xx = xe < 0.0F ? 0.0F : xe;
            const float s = std::sqrt(p.lam_d2 + p.cd[a] * xx);
            t = (p.ta + p.tc + p.td) - (s - p.lam_d) * p.gd;
            ops.fmul += 6;
            ops.fsqrt += 1;
        }
        float r = t + p.frac_half;
        ops.fmul += 2;
        if (r < 0.0F) {
            r = 0.0F;
        }
        ops.i64other += 1;
        return p.start_tick + static_cast<uint64_t>(r);
    }

    // Integer variant: Q32 ticks, no float.
    int64_t tq;
    if (k <= p.ka_last[a]) {
        const int64_t i = k - p.kca[a];
        int64_t xx = static_cast<int64_t>(p.a_a[a]) + static_cast<int64_t>(p.b_a[a]) * i;
        if (xx < 0) {
            xx = 0;
        }
        const uint32_t r = isqrt64(static_cast<uint64_t>(xx));
        const int64_t d = static_cast<int64_t>(r) - static_cast<int64_t>(p.lam_a_i);
        tq = d <= 0 ? 0 : static_cast<int64_t>((static_cast<uint64_t>(d) * p.g_a_i) >> p.sh_a);
        ops.i64mul += 2;
        ops.i64other += 3;
        ops.isqrt += 1;
    } else if (k <= p.kc_last[a]) {
        const int64_t i = k - (p.ka_last[a] + 1);
        tq = static_cast<int64_t>(p.cru_q[a] + static_cast<uint64_t>(i) * p.pc_q[a]);
        ops.i64mul += 1;
        ops.i64other += 1;
    } else {
        const int64_t i = p.kef[a] - k;
        int64_t xx = static_cast<int64_t>(p.a_d[a]) + static_cast<int64_t>(p.b_d[a]) * i;
        if (xx < 0) {
            xx = 0;
        }
        const uint32_t r = isqrt64(static_cast<uint64_t>(xx));
        const int64_t d = static_cast<int64_t>(r) - static_cast<int64_t>(p.lam_d_i);
        const int64_t dec =
            d <= 0 ? 0 : static_cast<int64_t>((static_cast<uint64_t>(d) * p.g_d_i) >> p.sh_d);
        tq = static_cast<int64_t>(p.total_q) - dec;
        ops.i64mul += 2;
        ops.i64other += 4;
        ops.isqrt += 1;
    }
    int64_t v = tq + p.frac_q + (1LL << 31U);
    ops.i64other += 3;
    if (v < 0) {
        v = 0;
    }
    return p.start_tick + static_cast<uint64_t>(v >> 32U);
}

void advanceCursor(Tick& tick, int64_t& frac_q, uint64_t total_q)
{
    const int64_t sum = frac_q + static_cast<int64_t>(total_q);
    const int64_t ip = (sum + (1LL << 31U)) >> 32U;
    tick += static_cast<uint64_t>(ip);
    frac_q = sum - (ip << 32U);
}

ProfileState profileAt(const Profile& p, float tau)
{
    ProfileState st;
    if (tau <= 0.0F) {
        st.v = p.v_in;
        return st;
    }
    if (tau <= p.t_acc) {
        st.v = p.v_in + p.a * tau;
        st.s = p.v_in * tau + 0.5F * p.a * tau * tau;
        return st;
    }
    const float t2 = tau - p.t_acc;
    if (t2 <= p.t_cru) {
        st.v = p.v_pk;
        st.s = p.d_acc + p.v_pk * t2;
        return st;
    }
    float t3 = t2 - p.t_cru;
    if (t3 > p.t_dec) {
        t3 = p.t_dec;
    }
    st.v = p.v_pk - p.a * t3;
    st.s = p.d_acc + p.d_cru + p.v_pk * t3 - 0.5F * p.a * t3 * t3;
    return st;
}

}  // namespace vertex::spike
