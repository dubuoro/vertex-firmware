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

// The heater of the bed (#262): its protection, the PID and the software duty. It stops nothing but
// its own output: the board stops on the fault it returns.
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
    float target() const { return target_c_; }
    float highestTarget() const { return highest_c_; }
    // Each pass of the state task; acts each 10 ms. A fault leaves the pin low.
    thermal::Fault poll(core::Tick now);
    void off();
    struct Reading
    {
        bool known = false;
        float celsius = 0.0F; // the mean of the last 500 ms
        float power = 0.0F;   // the duty of the heater, 0 to 1
    };
    Reading reading() const;

  private:
    hal::IHeaterSensor& sensor_;
    hal::IHeater& heater_;
    const core::EstopLatch& latch_;
    thermal::HeaterProtection protection_{thermal::Limits{}};
    thermal::Pid pid_;
    thermal::DutyAccumulator out_;
    thermal::PidGains gains_{};
    thermal::Thermistor thermistor_{};
    float highest_c_ = 0.0F;
    float target_c_ = 0.0F;
    float duty_ = 0.0F;
    float pid_sum_ = 0.0F;
    uint8_t pid_count_ = 0;
    float report_sum_ = 0.0F;
    uint8_t report_count_ = 0;
    float mean_c_ = 0.0F;
    bool mean_known_ = false;
    core::Tick next_sample_{};
};

} // namespace vertex::app
