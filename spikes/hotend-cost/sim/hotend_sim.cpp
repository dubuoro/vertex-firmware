// Host check of the hotend control math (issue #21, step 1). Throwaway.
//
// What the host can say, before the board: whether the integer path (a table with interpolation and
// a PID in 32 bits) is accurate enough to replace the float path, how the two behave in a loop around
// a model of a heated block, how many operations each does, and that the integer arithmetic never
// overflows 32 bits. It does NOT say how many cycles either takes on the Cortex-M0+: that is a
// measurement of the board (step 2) and no per-operation cost is assumed here.
//
//   g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Ishared sim/hotend_sim.cpp -o hotend_sim
//
// Exit status 0 when every check holds. The reference and the plant use double, which the spikes
// may (the report's note on rule 4); `shared/hotend_math.hpp` does not.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "hotend_math.hpp"

namespace {

// ---- reference, in double ---------------------------------------------------------------------
double refTemp(double adc)
{
    const double r = static_cast<double>(hotend::PULLUP_OHM) * adc / (hotend::ADC_MAX - adc);
    const double inv_t = 1.0 / 298.15 + std::log(r / hotend::R0_OHM) / hotend::BETA;
    return 1.0 / inv_t - 273.15;
}

double adcAt(double celsius)  // the count an NTC at that temperature gives
{
    const double r = hotend::R0_OHM * std::exp(hotend::BETA * (1.0 / (celsius + 273.15) - 1.0 / 298.15));
    return hotend::ADC_MAX * r / (r + hotend::PULLUP_OHM);
}

// ---- a float that counts what is done to it -----------------------------------------------------
struct Ops {
    long conv = 0, add = 0, mul = 0, div = 0, cmp = 0, logs = 0;
    long total() const { return conv + add + mul + div + cmp + logs; }
};
Ops g_ops;

struct Counted {
    float v;
    Counted(float x = 0.0f) : v(x) {}
};
Counted operator+(Counted a, Counted b) { ++g_ops.add; return Counted(a.v + b.v); }
Counted operator-(Counted a, Counted b) { ++g_ops.add; return Counted(a.v - b.v); }
Counted operator*(Counted a, Counted b) { ++g_ops.mul; return Counted(a.v * b.v); }
Counted operator/(Counted a, Counted b) { ++g_ops.div; return Counted(a.v / b.v); }
bool operator<(Counted a, Counted b) { ++g_ops.cmp; return a.v < b.v; }
bool operator>(Counted a, Counted b) { ++g_ops.cmp; return a.v > b.v; }
// Found by argument-dependent lookup from the templates of hotend_math.hpp, so they sit with the type.
Counted intToF(int x, Counted) { ++g_ops.conv; return Counted(static_cast<float>(x)); }
Counted logOf(Counted x) { ++g_ops.logs; return Counted(std::log(x.v)); }

// ---- the table the integer path reads -------------------------------------------------------------
template <int SHIFT>
std::vector<int16_t> makeTable()
{
    std::vector<int16_t> t((4096 >> SHIFT) + 1);
    for (size_t i = 0; i < t.size(); ++i) {
        const double adc = static_cast<double>(i << SHIFT);
        double c = adc < 1.0 ? 500.0 : (adc > 4094.0 ? -40.0 : refTemp(adc));  // the ends have no temperature
        c = std::min(500.0, std::max(-40.0, c));
        t[i] = static_cast<int16_t>(std::lround(c * hotend::TEMP_UNITS_PER_DEGREE));
    }
    return t;
}

template <int SHIFT>
double tableError(double lo_celsius, double hi_celsius, size_t* entries)
{
    const std::vector<int16_t> t = makeTable<SHIFT>();
    *entries = t.size();
    double worst = 0.0;
    for (int adc = static_cast<int>(std::ceil(adcAt(hi_celsius))); adc <= static_cast<int>(adcAt(lo_celsius)); ++adc) {
        const double got = static_cast<double>(hotend::tableToTemp16<SHIFT>(t.data(), adc)) / hotend::TEMP_UNITS_PER_DEGREE;
        worst = std::max(worst, std::fabs(got - refTemp(adc)));
    }
    return worst;
}

double floatError(double lo_celsius, double hi_celsius)
{
    double worst = 0.0;
    for (int adc = static_cast<int>(std::ceil(adcAt(hi_celsius))); adc <= static_cast<int>(adcAt(lo_celsius)); ++adc) {
        worst = std::max(worst, std::fabs(static_cast<double>(hotend::adcToCelsius<float>(adc)) - refTemp(adc)));
    }
    return worst;
}

// ---- a heated block -------------------------------------------------------------------------------
struct Plant {
    double temp = 25.0;      // the block
    double sensor = 25.0;    // what the NTC reads, a lag behind
    static constexpr double POWER_W = 40.0, CAPACITY_J_K = 22.0, LOSS_W_K = 0.15, AMBIENT = 25.0, SENSOR_TAU_S = 3.0;
    void step(double duty, double dt)
    {
        temp += dt * (POWER_W * duty - LOSS_W_K * (temp - AMBIENT)) / CAPACITY_J_K;
        sensor += dt * (temp - sensor) / SENSOR_TAU_S;
    }
    int adc() const { return static_cast<int>(std::lround(adcAt(sensor))); }
};

struct Run {
    std::vector<double> temp, duty;
};

constexpr double DT = 0.1;     // controller period, s
constexpr int PLANT_SUB = 10;  // plant steps per controller step
constexpr double SETPOINT = 215.0;
constexpr int STEPS = 3000;    // 300 s
// The gains are those of the board's image (shared/hotend_math.hpp).
constexpr float KP = hotend::KP, KI = hotend::KI, KD = hotend::KD;

Run runFloat()
{
    Plant p;
    hotend::PidFloat<float> pid{KP, KI * static_cast<float>(DT), KD / static_cast<float>(DT)};
    Run r;
    for (int k = 0; k < STEPS; ++k) {
        const float measured = hotend::adcToCelsius<float>(p.adc());
        const float u = pid.step(static_cast<float>(SETPOINT), measured);
        for (int s = 0; s < PLANT_SUB; ++s) {
            p.step(static_cast<double>(u), DT / PLANT_SUB);
        }
        r.temp.push_back(p.temp);
        r.duty.push_back(static_cast<double>(u));
    }
    return r;
}

hotend::PidFixed<int32_t> fixedGains(double scale)  // the loop's gains in integers, scaled
{
    const double per_count = scale / hotend::TEMP_UNITS_PER_DEGREE;
    return {static_cast<int32_t>(std::lround(KP * per_count * hotend::DUTY_ONE)),
            static_cast<int32_t>(std::lround(KI * DT * per_count * hotend::INTEGRAL_ONE)),
            static_cast<int32_t>(std::lround(KD / DT * per_count * hotend::DUTY_ONE))};
}

Run runFixed(bool* overflow_free)
{
    constexpr int SHIFT = 4;
    const std::vector<int16_t> table = makeTable<SHIFT>();
    Plant p;
    hotend::PidFixed<int32_t> pid = fixedGains(1.0);
    hotend::PidFixed<int64_t> shadow{pid.kp_q16, pid.ki_q24, pid.kd_q16};
    Run r;
    for (int k = 0; k < STEPS; ++k) {
        const int32_t measured = hotend::tableToTemp16<SHIFT>(table.data(), p.adc());
        const int32_t set = static_cast<int32_t>(SETPOINT * hotend::TEMP_UNITS_PER_DEGREE);
        const int32_t u = pid.step(set, measured);
        *overflow_free = *overflow_free && (u == shadow.step(set, measured));
        const double duty = static_cast<double>(u) / hotend::DUTY_ONE;
        for (int s = 0; s < PLANT_SUB; ++s) {
            p.step(duty, DT / PLANT_SUB);
        }
        r.temp.push_back(p.temp);
        r.duty.push_back(duty);
    }
    return r;
}

struct Metrics {
    double overshoot, settle_s, steady_error;
};

Metrics metrics(const Run& r)
{
    Metrics m{0.0, -1.0, 0.0};
    for (double t : r.temp) {
        m.overshoot = std::max(m.overshoot, t - SETPOINT);
    }
    for (size_t k = r.temp.size(); k-- > 0;) {
        if (std::fabs(r.temp[k] - SETPOINT) > 1.0) {
            m.settle_s = static_cast<double>(k + 1) * DT;  // from here on it stays within 1 degree
            break;
        }
    }
    double sum = 0.0;
    const size_t last = 600;  // the last 60 s
    for (size_t k = r.temp.size() - last; k < r.temp.size(); ++k) {
        sum += r.temp[k] - SETPOINT;
    }
    m.steady_error = sum / static_cast<double>(last);
    return m;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc >= 3 && std::string(argv[1]) == "--emit") {
        std::FILE* out = std::fopen(argv[2], "wb");
        if (out == nullptr) {
            return 1;
        }
        const std::vector<int16_t> t = makeTable<4>();
        std::fprintf(out, "// Generated by sim/hotend_sim.cpp --emit; do not edit. The temperature in 1/16 C of the NTC of\n"
                          "// hardware.md at every 16th ADC count (0 to 4096), for hotend::tableToTemp16<4>.\n#pragma once\n\n"
                          "#include <cstdint>\n\nnamespace hotend {\n\ninline constexpr int16_t NTC_TABLE_16[] = {");
        for (size_t i = 0; i < t.size(); ++i) {
            std::fprintf(out, "%s%d,", i % 12 == 0 ? "\n    " : " ", static_cast<int>(t[i]));
        }
        std::fprintf(out, "\n};\n\n}  // namespace hotend\n");
        std::fclose(out);
        return 0;
    }
    bool ok = true;
    constexpr double LO = 0.0, HI = 300.0;  // the hotend's range
    std::printf("Hotend control math, host check (issue #21, step 1). A model, not a measurement of the board.\n");
    std::printf("NTC 100 kOhm B3950, 4.7 kOhm pull-up, 12-bit ADC: %.0f C is count %.0f, %.0f C is count %.0f, 300 C is count %.0f.\n", LO,
                adcAt(LO), 25.0, adcAt(25.0), adcAt(HI));

    // 1. accuracy of the conversion
    std::printf("\nConversion error against double over %.0f to %.0f C, every ADC count of that range:\n", LO, HI);
    std::printf("  float path (logf and divisions): %.4f C\n", floatError(LO, HI));
    size_t n6, n5, n4, n3;
    const double e6 = tableError<6>(LO, HI, &n6), e5 = tableError<5>(LO, HI, &n5), e4 = tableError<4>(LO, HI, &n4), e3 = tableError<3>(LO, HI, &n3);
    std::printf("  table, 64 counts apart  (%3zu entries, %4zu bytes): %.4f C\n", n6, n6 * 2, e6);
    std::printf("  table, 32 counts apart  (%3zu entries, %4zu bytes): %.4f C\n", n5, n5 * 2, e5);
    std::printf("  table, 16 counts apart  (%3zu entries, %4zu bytes): %.4f C\n", n4, n4 * 2, e4);
    std::printf("  table,  8 counts apart  (%3zu entries, %4zu bytes): %.4f C\n", n3, n3 * 2, e3);
    std::printf("  one count of the ADC is %.2f C at 25 C and %.2f C at 300 C\n", refTemp(adcAt(25.0) + 1) - refTemp(adcAt(25.0)),
                refTemp(adcAt(300.0) + 1) - refTemp(adcAt(300.0)));
    ok = ok && floatError(LO, HI) < 0.05 && e4 < 0.25;

    // 2. operations per iteration
    g_ops = Ops{};
    (void)hotend::adcToCelsius<Counted>(2000);
    const Ops conv = g_ops;
    g_ops = Ops{};
    hotend::PidFloat<Counted> counted_pid{Counted(KP), Counted(KI), Counted(KD)};
    counted_pid.step(Counted(215.0f), Counted(100.0f));  // the first step has no derivative
    g_ops = Ops{};
    counted_pid.step(Counted(215.0f), Counted(100.5f));
    const Ops pid = g_ops;
    std::printf("\nOperations per iteration, float path (each is a library call on the Cortex-M0+):\n");
    std::printf("  conversion: %ld int-to-float, %ld add or subtract, %ld multiply, %ld divide, %ld log = %ld\n", conv.conv, conv.add, conv.mul,
                conv.div, conv.logs, conv.total());
    std::printf("  PID:        %ld add or subtract, %ld multiply, %ld compare = %ld (no divide, no log)\n", pid.add, pid.mul, pid.cmp, pid.total());
    std::printf("Integer path, by reading the code: the conversion is one table read, one 32-bit multiply and shifts;\n");
    std::printf("  the PID is three 32-bit multiplies and shifts. No divide, no log, no library call.\n");

    // 3. closed loop
    bool overflow_free = true;
    const Run f = runFloat();
    const Run x = runFixed(&overflow_free);
    const Metrics mf = metrics(f), mx = metrics(x);
    double max_dt = 0.0, max_du = 0.0;
    for (size_t k = 0; k < f.temp.size(); ++k) {
        max_dt = std::max(max_dt, std::fabs(f.temp[k] - x.temp[k]));
        max_du = std::max(max_du, std::fabs(f.duty[k] - x.duty[k]));
    }
    std::printf("\nClosed loop, %d s from 25 C to %.0f C, controller at %.0f Hz, a 40 W block of 22 J/K with a 3 s sensor lag:\n", STEPS / 10,
                SETPOINT, 1.0 / DT);
    std::printf("  %-8s overshoot %5.2f C, stays within 1 C from %5.1f s, steady-state error %+5.3f C\n", "float", mf.overshoot, mf.settle_s, mf.steady_error);
    std::printf("  %-8s overshoot %5.2f C, stays within 1 C from %5.1f s, steady-state error %+5.3f C\n", "integer", mx.overshoot, mx.settle_s, mx.steady_error);
    std::printf("  the two differ by at most %.3f C in temperature and %.4f in duty over the run\n", max_dt, max_du);
    ok = ok && mf.settle_s > 0 && mf.settle_s < 280.0 && mx.settle_s > 0 && mx.settle_s < 280.0 &&
         std::fabs(mf.settle_s - mx.settle_s) < 5.0 && max_dt < 0.5 && max_du < 0.25;

    // 4. no 32-bit overflow in the integer PID: the same steps in 64 bits give the same duty
    uint32_t seed = 12345;
    auto rnd = [&seed]() { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; };
    auto sweep = [&](double scale) {
        const hotend::PidFixed<int32_t> g = fixedGains(scale);
        hotend::PidFixed<int32_t> a = g;
        hotend::PidFixed<int64_t> b{g.kp_q16, g.ki_q24, g.kd_q16};
        bool same = true;
        for (int i = 0; i < 2'000'000; ++i) {
            const int32_t set = static_cast<int32_t>(rnd() % 5600u) - 400;  // -25 to 325 C
            const int32_t meas = static_cast<int32_t>(rnd() % 5600u) - 400;
            same = same && a.step(set, meas) == b.step(set, meas);
        }
        return same;
    };
    const bool same1 = sweep(1.0), same10 = sweep(10.0);
    std::printf("\nInteger PID, 2,000,000 random steps over -25 to 325 C: with the loop's gains the 32-bit result %s the 64-bit one, with\n"
                "ten times the gains it %s; the closed-loop run %s.\n",
                same1 ? "equals" : "DIFFERS FROM", same10 ? "equals it too" : "DIFFERS FROM it", overflow_free ? "agrees too" : "DIFFERS");
    ok = ok && same1 && same10 && overflow_free;

    // 5. the cut-off on raw counts
    constexpr double OVER_TEMP_C = 250.0;  // the limit of the bench runs: a 300 Ohm resistor (258 C) must trip it
    const hotend::Limits limits{static_cast<int>(std::ceil(adcAt(OVER_TEMP_C))), static_cast<int>(std::floor(adcAt(-20.0))), 20};
    const bool consts_ok = limits.adc_over_temp == hotend::BENCH_LIMITS.adc_over_temp && limits.adc_open == hotend::BENCH_LIMITS.adc_open &&
                           limits.adc_short == hotend::BENCH_LIMITS.adc_short && fixedGains(1.0).kp_q16 == hotend::KP_Q16 &&
                           fixedGains(1.0).ki_q24 == hotend::KI_Q24 && fixedGains(1.0).kd_q16 == hotend::KD_Q16;
    std::printf("\nThe limits and the integer gains in hotend_math.hpp are the ones computed here: %s.\n", consts_ok ? "yes" : "NO");
    ok = ok && consts_ok;
    bool cut_ok = hotend::fault(limits, limits.adc_over_temp) && !hotend::fault(limits, limits.adc_over_temp + 1);
    cut_ok = cut_ok && hotend::fault(limits, hotend::ADC_MAX) && hotend::fault(limits, limits.adc_open) && !hotend::fault(limits, limits.adc_open - 1);
    cut_ok = cut_ok && hotend::fault(limits, 0) && hotend::fault(limits, limits.adc_short);
    for (int adc = limits.adc_over_temp + 1; adc < limits.adc_open; ++adc) {
        const double c = refTemp(adc);
        cut_ok = cut_ok && !hotend::fault(limits, adc) && c < OVER_TEMP_C + 0.5 && c > -20.5;
    }
    std::printf("\nCut-off on the raw count: over temperature at count %d or less (%.0f C), open sensor at %d or more (-20 C), short at %d or less; %s.\n",
                limits.adc_over_temp, OVER_TEMP_C, limits.adc_open, limits.adc_short,
                cut_ok ? "the compare trips exactly there and nowhere between" : "FAILED");
    ok = ok && cut_ok;

    // the resistors of the bench, 5% parts: which of them must trip the cut-off
    std::printf("\nBench resistors, a 4.7 kOhm pull-up, counts at -5%%, nominal and +5%% of the resistor:\n");
    struct Part { double ohm; bool must_trip; };
    for (const Part part : {Part{99000.0, false}, Part{10000.0, false}, Part{1000.0, false}, Part{300.0, true}}) {
        int counts[3];
        bool all_as_expected = true;
        for (int i = 0; i < 3; ++i) {
            const double r = part.ohm * (i == 0 ? 0.95 : (i == 1 ? 1.0 : 1.05));
            counts[i] = static_cast<int>(std::lround(hotend::ADC_MAX * r / (r + hotend::PULLUP_OHM)));
            all_as_expected = all_as_expected && hotend::fault(limits, counts[i]) == part.must_trip;
        }
        std::printf("  %6.0f Ohm: counts %4d %4d %4d, about %.0f C: %s%s\n", part.ohm, counts[0], counts[1], counts[2], refTemp(counts[1]),
                    part.must_trip ? "trips the cut-off" : "does not trip", all_as_expected ? "" : "  <-- NOT AS EXPECTED");
        ok = ok && all_as_expected;
    }
    std::printf("  no resistor (open) reads %d, a short reads 0: both trip\n", hotend::ADC_MAX);
    ok = ok && hotend::fault(limits, hotend::ADC_MAX) && hotend::fault(limits, 0);

    std::printf("\n%s\n", ok ? "self-checks: OK" : "self-checks: FAILED");
    return ok ? 0 : 1;
}
