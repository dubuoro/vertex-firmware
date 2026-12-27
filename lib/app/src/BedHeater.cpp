#include "vertex/app/BedHeater.hpp"

namespace vertex::app
{

namespace
{
constexpr float PULLUP_OHM = 33000.0F; // hardware §1.1
constexpr float TARGET_MARGIN_C = 10.0F;
constexpr core::Ticks SAMPLE_PERIOD(20'000); // 10 ms
constexpr uint8_t WINDOW_SLOTS = 100;        // 1 s: the output switches at 1 Hz
constexpr uint8_t PID_READINGS = 10;
constexpr float PID_PERIOD_S = 0.1F;
// Single samples of the input jump to the open limit with the sensor in place (#303, ADR 0035).
constexpr uint8_t BAD_SAMPLES = 3;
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
        relay_.reset();
        target_c_ = celsius;
    } else {
        off();
    }
    return core::Status::Ok;
}

core::Status BedHeater::calibrate(float celsius)
{
    if (!(celsius > 0.0F && celsius <= highest_c_)) {
        return core::Status::BedTargetRange;
    }
    off();
    target_c_ = celsius;
    relay_.start(celsius);
    return core::Status::Ok;
}

void BedHeater::off()
{
    heater_.off();
    target_c_ = 0.0F;
    duty_ = 0.0F;
    pid_.reset();
    relay_.reset();
    slot_ = 0;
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
        // Held at the limit: a count that wraps would excuse a lasting fault again.
        if (bad_samples_ < BAD_SAMPLES && ++bad_samples_ < BAD_SAMPLES) {
            heater_.off(); // no power on a sample not trusted
            return thermal::Fault::None;
        }
        off();
        pid_sum_ = 0.0F;
        pid_count_ = 0;
        next_block_ = 0;
        block_count_ = 0;
        return latch_.tripped() ? thermal::Fault::None : fault;
    }
    bad_samples_ = 0;
    pid_sum_ += thermal::celsius(count, thermistor_);
    if (++pid_count_ == PID_READINGS) {
        blocks_[next_block_] = pid_sum_ / static_cast<float>(PID_READINGS);
        next_block_ = static_cast<uint8_t>((next_block_ + 1U) % MEAN_BLOCKS);
        block_count_ =
            block_count_ < MEAN_BLOCKS ? static_cast<uint8_t>(block_count_ + 1U) : MEAN_BLOCKS;
        float total = 0.0F;
        for (uint8_t i = 0; i < block_count_; ++i) {
            total += blocks_[i];
        }
        mean_c_ = total / static_cast<float>(block_count_);
        if (relay_.active()) {
            duty_ = relay_.update(mean_c_, PID_PERIOD_S);
            if (relay_.done() && target_c_ > 0.0F) {
                // Off without off(), which would forget the result.
                heater_.off();
                target_c_ = 0.0F;
                slot_ = 0;
                window_duty_ = 0.0F;
            }
        } else {
            duty_ = pid_.update(mean_c_, target_c_, PID_PERIOD_S, gains_);
        }
        pid_sum_ = 0.0F;
        pid_count_ = 0;
    }
    if (latch_.tripped()) {
        return thermal::Fault::None;
    }
    // A window starts with the first duty over 0, so a new target does not wait out a window.
    if (slot_ == 0) {
        window_duty_ = duty_;
    }
    heater_.set(target_c_ > 0.0F && static_cast<float>(slot_) < window_duty_ * WINDOW_SLOTS);
    if (window_duty_ > 0.0F) {
        slot_ = static_cast<uint8_t>((slot_ + 1U) % WINDOW_SLOTS);
    }
    if (latch_.tripped()) {
        heater_.off(); // a stop in an interrupt, between the check and here
    }
    return thermal::Fault::None;
}

BedHeater::Reading BedHeater::reading() const
{
    if (block_count_ == 0) {
        return {};
    }
    return {true, mean_c_, target_c_ > 0.0F ? duty_ : 0.0F};
}

} // namespace vertex::app
