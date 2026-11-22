#pragma once

namespace vertex::hal
{

// Restarts the board at INIT (state §6). On hardware it does not return; the host fake records
// the call and does, so a test can see it.
class IBoardReset
{
  public:
    virtual void reset() = 0;

  protected:
    ~IBoardReset() = default;
};

} // namespace vertex::hal
