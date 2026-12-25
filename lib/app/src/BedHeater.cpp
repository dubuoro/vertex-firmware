#include "vertex/app/BedHeater.hpp"

namespace vertex::app
{

namespace
{
constexpr float PULLUP_OHM = 33000.0F; // hardware §1.1
constexpr float TARGET_MARGIN_C = 10.0F;
constexpr core::Ticks SAMPLE_PERIOD(20'000); // 10 ms
constexpr uint8_t PID_READINGS = 10;
constexpr float PID_PERIOD_S = 0.1F;
constexpr uint8_t REPORT_READINGS = 50; // 500 ms
} // namespace

void BedHeater::configure(const core::HeaterConfig& config, float max_temp_c)
{
    thermistor_ = {config.thermistor_beta, config.thermistor_r25_ohm, PULLUP_OHM};
    protection_ = thermal::HeaterProtection(thermal::bedLimits(thermistor_, max_temp_c));
    gains_ = {config.pid_kp, config.pid_ki, config.pid_kd};
    highest_c_ = max_temp_c - TARGET_MARGIN_C;
}

core::Status BedHeater::setTarget(float celsius)
{
    if (!(celsius >= 0.0F && celsius <= highest_c_)) {
        return core::Status::BedTargetRange;
    }
    if (celsius > 0.0F) {
        target_c_ = celsius;
    } else {
        off();
    }
    return core::Status::Ok;
}

void BedHeater::off()
{
    heater_.off();
    target_c_ = 0.0F;
    duty_ = 0.0F;
    pid_.reset();
    out_.reset();
}

thermal::Fault BedHeater::poll(core::Tick now)
{
    if (latch_.tripped()) {
        heater_.off();
    }
    if (now < next_sample_) {
        return thermal::Fault::None;
    }
    next_sample_ = now + SAMPLE_PERIOD;
    uint16_t count = 0;
    thermal::Fault fault = thermal::Fault::Sensor; // a sensor that is not read is a fault
    if (sensor_.read(count) == core::Status::Ok) {
        fault = protection_.sample(count, target_c_, now);
    }
    if (fault != thermal::Fault::None) {
        off();
        mean_known_ = false;
        report_sum_ = 0.0F;
        report_count_ = 0;
        return latch_.tripped() ? thermal::Fault::None : fault;
    }
    const float celsius = thermal::celsius(count, thermistor_);
    report_sum_ += celsius;
    if (++report_count_ == REPORT_READINGS) {
        mean_c_ = report_sum_ / static_cast<float>(REPORT_READINGS);
        mean_known_ = true;
        report_sum_ = 0.0F;
        report_count_ = 0;
    }
    pid_sum_ += celsius;
    if (++pid_count_ == PID_READINGS) {
        duty_ = pid_.update(pid_sum_ / static_cast<float>(PID_READINGS), target_c_, PID_PERIOD_S,
                            gains_);
        pid_sum_ = 0.0F;
        pid_count_ = 0;
    }
    if (latch_.tripped()) {
        return thermal::Fault::None;
    }
    heater_.set(target_c_ > 0.0F && out_.step(duty_));
    if (latch_.tripped()) {
        heater_.off(); // a stop in an interrupt, between the check and here
    }
    return thermal::Fault::None;
}

BedHeater::Reading BedHeater::reading() const
{
    if (!mean_known_) {
        return {};
    }
    return {true, mean_c_, target_c_ > 0.0F ? duty_ : 0.0F};
}

} // namespace vertex::app
