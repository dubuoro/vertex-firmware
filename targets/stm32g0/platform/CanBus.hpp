#pragma once

// The CAN bus of the toolhead: FDCAN2 in classic mode (#75).
#include "vertex/hal/ICanBus.hpp"

namespace vertex::platform
{

// Frames are read out of the controller by receive(), with no interrupt: the reception FIFO holds
// three, and the state task looks at every pass. send() from an interrupt returns TxFull.
// TODO(#87): the reception moves to the interrupt, so that an ESTOP sets the latch from it.
class CanBus final : public hal::ICanBus
{
  public:
    // After initClocks().
    [[nodiscard]] core::Status init();
    [[nodiscard]] core::Status send(const hal::CanFrame& frame) override;
    [[nodiscard]] bool receive(hal::CanFrame& out) override;
    hal::CanBusState state() const override;
    [[nodiscard]] core::Status recover() override;

  private:
    bool ready_ = false;
};

} // namespace vertex::platform
