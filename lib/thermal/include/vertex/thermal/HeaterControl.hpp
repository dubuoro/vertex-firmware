#pragma once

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
