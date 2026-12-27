#pragma once

#include <cstdint>

#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/hal/IHeater.hpp"
#include "vertex/hal/IHeaterSensor.hpp"
#include "vertex/thermal/HeaterControl.hpp"
#include "vertex/thermal/HeaterProtection.hpp"

namespace vertex::app
{

// The heater of the bed (#262): its protection, the PID and the 1 Hz software PWM. It stops nothing
// but its own output: the board stops on the fault it returns.
class BedHeater
{
  public:
    BedHeater(hal::IHeaterSensor& sensor, hal::IHeater& heater, const core::EstopLatch& latch)
        : sensor_(sensor), heater_(heater), latch_(latch)
    {
    }
    void configure(const core::HeaterConfig& config, float max_temp_c);
    // 0 is off. Over the highest is refused, not clamped.
    [[nodiscard]] core::Status setTarget(float celsius);
    // Tune by the relay method at this target (#263). The range of setTarget, and above 0.
    [[nodiscard]] core::Status calibrate(float celsius);
    bool calibrating() const { return relay_.active() && !relay_.done(); }
    // The gains of a calibration that ended, by the rule of the bed, until off() or a new target.
    bool calibrated(thermal::PidGains& out) const
    {
        out = thermal::bedGains(relay_.gains());
        return relay_.done();
    }
    float target() const { return target_c_; }
    float highestTarget() const { return highest_c_; }
    // Each pass of the state task; acts each 10 ms. A bad sample leaves the pin low; a fault is
    // returned at the third in a row.
    thermal::Fault poll(core::Tick now);
    void off();
    struct Reading
    {
        bool known = false;
        float celsius = 0.0F; // the mean of the last 1 s
        float power = 0.0F;   // the duty of the heater, 0 to 1
    };
    Reading reading() const;

  private:
    hal::IHeaterSensor& sensor_;
    hal::IHeater& heater_;
    const core::EstopLatch& latch_;
    thermal::HeaterProtection protection_{thermal::Limits{}};
    // At full power the bed rose 0.3 degC/s, and peaked 3.3 degC over a target of 60 (#262).
    thermal::Pid pid_{0.1F};
    thermal::Relay relay_;
    uint8_t slot_ = 0;         // of the window of 1 s, in samples
    float window_duty_ = 0.0F; // held for the whole window: one on and one off
    thermal::PidGains gains_{};
    thermal::Thermistor thermistor_{};
    float highest_c_ = 0.0F;
    float target_c_ = 0.0F;
    float duty_ = 0.0F;
    float pid_sum_ = 0.0F;
    uint8_t pid_count_ = 0;
    // The means of the last blocks of 100 ms: together the window of the PWM, so that both halves
    // of its switching are in every mean.
    static constexpr uint8_t MEAN_BLOCKS = 10;
    float blocks_[MEAN_BLOCKS]{};
    uint8_t next_block_ = 0;
    uint8_t block_count_ = 0; // of the blocks filled; 0 is no temperature
    float mean_c_ = 0.0F;
    core::Tick next_sample_{};
    uint8_t bad_samples_ = 0; // in a row
};

} // namespace vertex::app
