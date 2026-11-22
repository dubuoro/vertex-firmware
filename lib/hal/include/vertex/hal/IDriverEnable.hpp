#pragma once

namespace vertex::hal
{

// The enable line of the stepper drivers: one shared line on the main board, the extruder's on
// the toolhead. Contract: disabled from reset; disable() is idempotent, does not block and is
// callable from an interrupt (it is the hardware effect of the e-stop); enabled() reports what
// the line was last told, not the state of the drivers.
class IDriverEnable
{
  public:
    virtual void enable() = 0;
    virtual void disable() = 0;
    virtual bool enabled() const = 0;

  protected:
    ~IDriverEnable() = default;
};

} // namespace vertex::hal
