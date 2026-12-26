#pragma once

#include <cstdint>

// The control of a heater (#261): a PID and the software duty of an output that is on or off.
namespace vertex::thermal
{

// Klipper's scale: an output of 255 is the full duty.
struct PidGains
{
    float kp;
    float ki;
    float kd;
};

class Pid
{
  public:
    // Over this rise the heater is climbing by itself and the integral waits: what it gathers on
    // the way is overshoot. No limit by default.
    explicit Pid(float integrate_to_c_s = 1.0e9f) : integrate_to_c_s_(integrate_to_c_s) {}
    // One period of `dt_s`: the duty, 0 to 1. A target of 0 is off and clears the state.
    float update(float temp_c, float target_c, float dt_s, const PidGains& gains);
    void reset();

  private:
    float integrate_to_c_s_;
    float integral_ = 0.0f; // of the output, 0 to 255
    float slope_c_s_ = 0.0f;
    float last_c_ = 0.0f;
    bool started_ = false;
};

// The calibration of a heater by the relay method (#263): full power under the target and off over
// it; the amplitude and the period of the oscillation give the gains by Ziegler and Nichols.
class Relay
{
  public:
    void start(float target_c);
    void reset() { *this = Relay(); } // not active, not done
    // One period of `dt_s`: the duty, 0 or 1. 0 once done or not active.
    float update(float temp_c, float dt_s);
    bool active() const { return active_; } // started, done or not
    bool done() const;
    PidGains gains() const; // zeros until done

  private:
    static constexpr uint8_t CYCLES = 3; // averaged
    bool active_ = false;
    bool heating_ = false;
    float target_c_ = 0.0f;
    float high_c_ = 0.0f;
    float low_c_ = 0.0f;
    float since_off_s_ = 0.0f;
    uint8_t switch_offs_ = 0;
    float period_sum_s_ = 0.0f;
    float amplitude_sum_c_ = 0.0f;
};

// The gains of a bed from those of the relay formula: no derivative and three times the integral.
// With the plain ones the bed of this machine left its band (#263, ADR 0033).
constexpr PidGains bedGains(const PidGains& found)
{
    return {found.kp, 3.0f * found.ki, 0.0f};
}

// A duty as on and off slots of equal length: the mean of the slots is the duty.
class DutyAccumulator
{
  public:
    bool step(float duty);
    void reset() { sum_ = 0.0f; }

  private:
    float sum_ = 0.0f;
};

} // namespace vertex::thermal
