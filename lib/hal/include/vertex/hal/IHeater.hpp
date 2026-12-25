#pragma once

namespace vertex::hal
{

// The output of a heater. Contract: off from reset; off() is idempotent, does not block and is
// callable from an interrupt; on() reports what the output was last told.
// shortcut: on or off only; a duty arrives with the control (#261).
class IHeater
{
  public:
    virtual void set(bool on) = 0;
    virtual void off() = 0;
    virtual bool on() const = 0;

  protected:
    ~IHeater() = default;
};

} // namespace vertex::hal
