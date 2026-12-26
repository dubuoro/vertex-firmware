#include "vertex/thermal/HeaterControl.hpp"

namespace vertex::thermal
{

namespace
{
constexpr float FULL = 255.0f;
// The derivative is smoothed over this: one count of the ADC is otherwise a fast slope.
constexpr float SMOOTH_S = 1.0f;
// The relay switches this far from the target, so that the noise of the ADC does not switch it.
constexpr float HYSTERESIS_C = 1.0f;
constexpr float PI_F = 3.14159265f;

float within(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}
} // namespace

float Pid::update(float temp_c, float target_c, float dt_s, const PidGains& gains)
{
    if (!(target_c > 0.0f)) {
        reset();
        return 0.0f;
    }
    // On the measurement, so a change of target gives no kick.
    const float slope = started_ ? (temp_c - last_c_) / dt_s : 0.0f;
    slope_c_s_ += (slope - slope_c_s_) * (dt_s / (SMOOTH_S + dt_s));
    last_c_ = temp_c;
    started_ = true;

    const float error = target_c - temp_c;
    const float rest = gains.kp * error - gains.kd * slope_c_s_;
    const float integral = within(integral_ + gains.ki * error * dt_s, 0.0f, FULL);
    // Frozen while the output is saturated and the error pushes the same way, and while the rise
    // is over the limit.
    const float wanted = rest + integral;
    const bool climbing = error > 0.0f && slope_c_s_ > integrate_to_c_s_;
    if (!climbing && !(wanted > FULL && error > 0.0f) && !(wanted < 0.0f && error < 0.0f)) {
        integral_ = integral;
    }
    return within((rest + integral_) / FULL, 0.0f, 1.0f);
}

void Pid::reset()
{
    integral_ = 0.0f;
    slope_c_s_ = 0.0f;
    started_ = false;
}

void Relay::start(float target_c)
{
    reset();
    active_ = true;
    heating_ = true;
    target_c_ = target_c;
}

// A cycle runs from one switch-off to the next. The first one still carries the warm-up and is
// dropped; CYCLES more are averaged.
float Relay::update(float temp_c, float dt_s)
{
    if (!active_ || done()) {
        return 0.0f;
    }
    since_off_s_ += dt_s;
    high_c_ = temp_c > high_c_ ? temp_c : high_c_;
    low_c_ = temp_c < low_c_ ? temp_c : low_c_;
    if (heating_ && temp_c > target_c_ + HYSTERESIS_C) {
        heating_ = false;
        ++switch_offs_;
        if (switch_offs_ > 2U) {
            period_sum_s_ += since_off_s_;
            amplitude_sum_c_ += 0.5f * (high_c_ - low_c_);
        }
        since_off_s_ = 0.0f;
        high_c_ = temp_c;
        low_c_ = temp_c;
    } else if (!heating_ && temp_c < target_c_ - HYSTERESIS_C) {
        heating_ = true;
    }
    return heating_ && !done() ? 1.0f : 0.0f;
}

bool Relay::done() const
{
    return switch_offs_ >= CYCLES + 2U;
}

PidGains Relay::gains() const
{
    if (!done()) {
        return {};
    }
    const float period = period_sum_s_ / static_cast<float>(CYCLES);
    const float amplitude = amplitude_sum_c_ / static_cast<float>(CYCLES);
    // The relay swings the output by half of full scale around its middle.
    const float ultimate = 4.0f * (0.5f * FULL) / (PI_F * amplitude);
    const float kp = 0.6f * ultimate;
    return {kp, kp / (0.5f * period), kp * period / 8.0f};
}

bool DutyAccumulator::step(float duty)
{
    sum_ += duty;
    if (sum_ < 1.0f) {
        return false;
    }
    sum_ -= 1.0f;
    return true;
}

} // namespace vertex::thermal
