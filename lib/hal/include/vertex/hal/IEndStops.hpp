#pragma once

#include <cstdint>

namespace vertex::hal
{

// The minimum switches of the three axes (X_MIN, Y_MIN, Z_MIN), normally closed to ground: a cut
// wire reads as pressed (hardware §1.1).
//
// Contract: pressed() reads the pin and does not block. arm(axis) arms the stop of one axis and
// clears fired(): from then on, the moment that switch presses, the step output is aborted from the
// interrupt of the edge, with the effect of the e-stop on the output (IStepOutput::abort), and
// fired() reads true. At most one axis is armed. disarm() is idempotent and leaves fired() as it
// was. A board with no switches wired reports available() false, and nothing is armed on it.
class IEndStops
{
  public:
    virtual bool available() const = 0;
    virtual bool pressed(uint8_t axis) const = 0;
    virtual void arm(uint8_t axis) = 0;
    virtual void disarm() = 0;
    virtual bool fired() const = 0;

  protected:
    ~IEndStops() = default;
};

} // namespace vertex::hal
