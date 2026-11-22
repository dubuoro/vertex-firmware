// Hotend control math for the cost spike (issue #21). Throwaway.
//
// The loop of a hotend on the STM32G0 (Cortex-M0+, no FPU): an ADC count becomes a temperature, a
// PID turns the error into a duty, and a raw-count comparison cuts the heater. Two versions of the
// first two stages, to be timed on the board: `float`, where every operation is a library call, and
// integers, where a table with interpolation and a PID in 32 bits do the same work.
//
// No `double` here: this header is built for the toolhead. The reference in the host harness
// (sim/hotend_sim.cpp) is the only place that uses it.
#pragma once

#include <cmath>
#include <cstdint>

namespace hotend {

// ---- the sensor and the divider (hardware.md section 2) ---------------------------------------
inline constexpr int ADC_MAX = 4095;                // 12 bit
inline constexpr float PULLUP_OHM = 4700.0f;        // from 3V3 to the node; the NTC goes to ground
inline constexpr float R0_OHM = 100000.0f;          // NTC 100 kOhm at 25 C
inline constexpr float BETA = 3950.0f;              // B3950
inline constexpr float INV_T0 = 1.0f / 298.15f;     // 1 / 25 C in kelvin
inline constexpr float INV_R0 = 1.0f / R0_OHM;
inline constexpr float INV_BETA = 1.0f / BETA;
inline constexpr float KELVIN = 273.15f;

// ---- the loop of the spike, shared by the host check and the board's image ---------------------
inline constexpr float CONTROL_PERIOD_S = 0.1f;  // the control iteration, 10 Hz
// Duty per degree, per degree and second, per degree/second. Chosen in the host check so that the loop
// settles and the derivative does not amplify the quantisation of the ADC; not tuned for a real block.
inline constexpr float KP = 0.06f, KI = 0.008f, KD = 0.03f;
// The same gains in the integer path (the host check recomputes them from the ones above and compares).
inline constexpr int32_t KP_Q16 = 246, KI_Q24 = 839, KD_Q16 = 1229;

// ---- float path -------------------------------------------------------------------------------
// F is `float` on the board; the host harness instantiates a type that counts operations.
inline float intToF(int x, float) { return static_cast<float>(x); }
inline float logOf(float x) { return std::log(x); }

// ADC count to degrees Celsius by the Beta equation. A count of 0 or ADC_MAX has no temperature and
// the caller treats it as a fault (see `fault`).
template <typename F>
F adcToCelsius(int adc)
{
    const F a = intToF(adc, F());
    const F r = F(PULLUP_OHM) * a / (F(static_cast<float>(ADC_MAX)) - a);  // the NTC's resistance
    const F inv_t = F(INV_T0) + logOf(r * F(INV_R0)) * F(INV_BETA);
    return F(1.0f) / inv_t - F(KELVIN);
}

// PID on the measurement, in float. Output is a duty from 0 to 1. The gains are not tuned: they make
// a loop that settles in the host model, which is enough to compare two implementations of it.
template <typename F>
struct PidFloat {
    F kp, ki_dt, kd_over_dt;  // per degree, per degree and sample, per degree and per sample
    F integral = F(0.0f);
    F previous = F(0.0f);
    bool first = true;

    F step(F setpoint, F measured)
    {
        const F e = setpoint - measured;
        integral = integral + ki_dt * e;
        if (integral < F(0.0f)) {
            integral = F(0.0f);
        }
        if (integral > F(1.0f)) {
            integral = F(1.0f);
        }
        const F d = first ? F(0.0f) : kd_over_dt * (measured - previous);
        first = false;
        previous = measured;
        F u = kp * e + integral - d;
        if (u < F(0.0f)) {
            u = F(0.0f);
        }
        if (u > F(1.0f)) {
            u = F(1.0f);
        }
        return u;
    }
};

// ---- integer path -----------------------------------------------------------------------------
// Temperatures are in 1/16 degree, a duty is a Q16 number (65536 is 1.0), the integral is Q24.
inline constexpr int TEMP_UNITS_PER_DEGREE = 16;
inline constexpr int32_t DUTY_ONE = 1 << 16;
inline constexpr int32_t INTEGRAL_ONE = 1 << 24;

// Table of temperatures at ADC counts spaced 2^SHIFT apart; entry i is the temperature at count
// i << SHIFT, so the table has (4096 >> SHIFT) + 1 entries. Linear interpolation between them.
template <int SHIFT>
int32_t tableToTemp16(const int16_t* table, int adc)
{
    const int index = adc >> SHIFT;
    const int frac = adc & ((1 << SHIFT) - 1);
    const int32_t lo = table[index];
    const int32_t hi = table[index + 1];
    return lo + (((hi - lo) * frac) >> SHIFT);
}

// PID in integers. Acc is the type of the products: int32_t on the board, int64_t in the host check
// that no product of the swept range overflows 32 bits.
template <typename Acc = int32_t>
struct PidFixed {
    int32_t kp_q16;       // duty (Q16) per 1/16 degree
    int32_t ki_q24;       // duty (Q24) per 1/16 degree and sample
    int32_t kd_q16;       // duty (Q16) per 1/16 degree of change between samples
    int32_t integral_q24 = 0;
    int32_t previous = 0;
    bool first = true;

    int32_t step(int32_t setpoint, int32_t measured)  // returns a Q16 duty
    {
        const int32_t e = setpoint - measured;
        Acc i = static_cast<Acc>(integral_q24) + static_cast<Acc>(ki_q24) * e;
        if (i < 0) {
            i = 0;
        }
        if (i > INTEGRAL_ONE) {
            i = INTEGRAL_ONE;
        }
        integral_q24 = static_cast<int32_t>(i);
        const Acc d = first ? 0 : static_cast<Acc>(kd_q16) * (measured - previous);
        first = false;
        previous = measured;
        Acc u = static_cast<Acc>(kp_q16) * e + (static_cast<Acc>(integral_q24) >> 8) - d;
        if (u < 0) {
            u = 0;
        }
        if (u > DUTY_ONE) {
            u = DUTY_ONE;
        }
        return static_cast<int32_t>(u);
    }
};

// ---- the cut-off ----------------------------------------------------------------------------
// The heater is cut on the raw count, with no conversion: a hotter NTC is a smaller count, and a
// sensor that is open or short is a count at an end of the range. The limits are those of the spike,
// not the protection of phase 7.
struct Limits {
    int adc_over_temp;  // at or below: hotter than the limit
    int adc_open;       // at or above: colder than any real hotend, or an NTC that is not there
    int adc_short;      // at or below: a short, no real NTC reads this
};

// The limits of the bench runs: 250 C (a count of 273 or less), -20 C (4076 or more) and a short
// (20 or less). The host check recomputes them and compares.
inline constexpr Limits BENCH_LIMITS{273, 4076, 20};

inline bool fault(const Limits& limits, int adc)
{
    return adc <= limits.adc_over_temp || adc >= limits.adc_open || adc <= limits.adc_short;
}

}  // namespace hotend
