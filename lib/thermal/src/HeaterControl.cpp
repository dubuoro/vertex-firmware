#include "vertex/thermal/HeaterControl.hpp"

namespace vertex::thermal
{

namespace
{
constexpr float FULL = 255.0f;
// The derivative is smoothed over this: one count of the ADC is otherwise a fast slope.
constexpr float SMOOTH_S = 1.0f;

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
