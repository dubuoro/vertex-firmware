#pragma once

namespace vertex::hal
{

// Restarts the board into its CAN bootloader (update section 2). On hardware it does not return;
// the host fake records the call and does, so a test can see it.
class IBootloader
{
  public:
    virtual void enter() = 0;

  protected:
    ~IBootloader() = default;
};

} // namespace vertex::hal
