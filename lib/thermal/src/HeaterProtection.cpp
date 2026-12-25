#include "vertex/thermal/HeaterProtection.hpp"

#include <cmath>

namespace vertex::thermal
{

namespace
{
constexpr float ADC_FULL = 4095.0f;
constexpr float T25_K = 298.15f;
constexpr float ZERO_C_K = 273.15f;
constexpr float TICKS_PER_S = 2'000'000.0f;
// A late pass must not count its whole gap into the drift as one sample.
constexpr core::Ticks MAX_STEP(200'000); // 100 ms
} // namespace

float celsius(uint16_t count, const Thermistor& thermistor)
{
    const float c = static_cast<float>(count);
    const float ohm = thermistor.pullup_ohm * c / (ADC_FULL - c);
    return 1.0f / (1.0f / T25_K + std::log(ohm / thermistor.r25_ohm) / thermistor.beta) - ZERO_C_K;
}

uint16_t countAt(float temp_c, const Thermistor& thermistor)
{
    const float ohm = thermistor.r25_ohm *
                      std::exp(thermistor.beta * (1.0f / (temp_c + ZERO_C_K) - 1.0f / T25_K));
    return static_cast<uint16_t>(ADC_FULL * ohm / (ohm + thermistor.pullup_ohm) + 0.5f);
}

Limits bedLimits(const Thermistor& thermistor, float max_temp_c)
{
    Limits limits;
    limits.thermistor = thermistor;
    limits.over_count = countAt(max_temp_c, thermistor);
    limits.open_count = countAt(0.0f, thermistor);
    limits.rise_period = core::Ticks(120'000'000); // 60 s: a bed is slow
    return limits;
}

Fault HeaterProtection::sample(uint16_t count, float target_c, core::Tick now)
{
    // The short first: it reads under the count of the over-temperature.
    if (count <= limits_.short_count || count >= limits_.open_count) {
        return Fault::Sensor;
    }
    if (count <= limits_.over_count) {
        return Fault::OverTemp;
    }
    temperature_c_ = celsius(count, limits_.thermistor);
    const core::Ticks gap = now - last_;
    last_ = now;
    if (target_c != target_c_) {
        target_c_ = target_c;
        reached_ = false;
        rise_from_c_ = temperature_c_;
        rise_since_ = now;
        drift_cs_ = 0.0f;
        return Fault::None;
    }
    if (!(target_c_ > 0.0f)) {
        return Fault::None;
    }
    const float under = target_c_ - limits_.band_c - temperature_c_;
    if (!(under > 0.0f)) {
        reached_ = true;
        drift_cs_ = 0.0f;
        return Fault::None;
    }
    if (reached_) {
        const core::Ticks step = gap < MAX_STEP ? gap : MAX_STEP;
        drift_cs_ += under * (static_cast<float>(step.count()) / TICKS_PER_S);
        return drift_cs_ < limits_.drift_limit_cs ? Fault::None : Fault::Runaway;
    }
    if (!(temperature_c_ < rise_from_c_ + limits_.rise_c)) {
        rise_from_c_ = temperature_c_;
        rise_since_ = now;
        return Fault::None;
    }
    return now - rise_since_ < limits_.rise_period ? Fault::None : Fault::Runaway;
}

} // namespace vertex::thermal
